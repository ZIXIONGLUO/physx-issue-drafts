# Articulations: the maximum joint velocity is stored per axis, but the CPU step and the inverse dynamics queries read it by dof index

## Summary

`setMaxJointVelocity(axis, maxJointV)` stores one limit per axis (`eTWIST` to `eZ`), and the solver's velocity limit reads it per axis. Two CPU functions read it by dof index instead: `computeLinkStates()`, which runs at every CPU simulation step, and `computeLinkVelocities()` with scratch data, which `computeCoriolisCompensation()`, `computeJointAcceleration()` and the deprecated `computeLambda()` use. A joint's dofs are numbered from 0 over its unlocked axes, so there every 1-dof joint gets the eTWIST axis's limit, which is only right for a revolute joint about eTWIST. A spherical joint gets the right limits only if its unlocked axes start at eTWIST with no gap.

Both functions compute ratio = min(1, limit / |speed|) over every dof of the articulation, multiply every joint velocity by it and write the result back. One joint's wrong limit therefore slows down the whole articulation. The queries also change the joint velocities in the caller's cache and compute their results from the scaled velocities.

Only joints whose axes have different limits are affected: the default (100 rad/s) and the deprecated `setMaxJointVelocity(maxJointV)` put the same value on every axis. A natural way to get there is to raise the limit of the axis a joint turns about. With PhysX 5.9.0, a revolute joint about eSWING2 is then still held at eTWIST's 100 rad/s.

Immediate mode creates the articulation with the last axis's (`eZ`) value of `PxArticulationJointDataRC::maxJointVelocity[]` on every axis, so a joint loses the limit of its own axis in the solver too. Immediate-mode stepping also runs `computeLinkStates()`.

Per-axis limits came with 5.6.0 ("Support of per-axis maxJointVelocity." in the changelog). The GPU simulation step reads them per axis.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the twist-limited and siblings cases of the reproduction program below. It is drawn from the link poses at every step, recorded by a separate program with the same setup. Fixed base, gravity, no damping, no joint friction. Every joint is a revolute joint about eSWING2 (rotation about Z), and every pendulum is a 1 m link that starts horizontal.

- Row 1: a pendulum after `setMaxJointVelocity(eTWIST, 0.5f)`. The eTWIST axis is locked; the joint turns about eSWING2, whose limit stays at the default 100 rad/s. Left (PhysX 5.9.0): it creeps and never gets faster than 0.75 rad/s. The grey pendulum behind it is the same articulation without that call. Right (with the fix): it swings exactly like the grey one.
- Row 2: two pendulums on the same fixed base, A and B, with `setMaxJointVelocity(eTWIST, 0.5f)` on B only. With a fixed base they do not act on each other. Left: A is slowed down exactly like B, although nothing was set on it: every joint velocity of the articulation is scaled by the same ratio. Right: both swing exactly like the grey pair without the call.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

The limit is stored per axis (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:266`):

```cpp
PxReal maxJointVelocity[PxArticulationAxis::eCOUNT];
```

The solver's velocity limit is set up per axis (`j.maxJointVelocity[i]`, `physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2445` and `:2522`) and clamps each dof on its own (4396-4401, 4490-4496). `computeLinkStates()` in the same file reads the limit by dof index, then scales every joint velocity of the articulation and writes it back (lines 3711-3716 and 3779-3781):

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

`computeLinkVelocities(ArticulationData&, ScratchData&)` does the same (lines 3927 and 3959-3962) when it is given joint velocities (3918). The queries that give it the caller's joint velocities are `computeCoriolisCompensation()` (`DyFeatherstoneInverseDynamic.cpp:612`), `computeJointAcceleration()` (`DyFeatherstoneForwardDynamic.cpp:2343`) and the deprecated `computeLambda()` (`DyFeatherstoneInverseDynamic.cpp:1400`, the articulation's own joint velocities). The other queries pass none. The axis of dof `ind` is the joint's `dofIds[ind]`.

In immediate mode, `immArticulation::initJointCore()` calls the setter for all axes once per axis (`physx/source/immediatemode/src/NpImmediateMode.cpp:892`), so the last axis's value is left on every axis:

```cpp
for(PxU32 i=0; i<PxArticulationAxis::eCOUNT; i++)
{
    core.setLimit(PxArticulationAxis::Enum(i), inboundJoint.limits[i]);
    core.setDrive(PxArticulationAxis::Enum(i), inboundJoint.drives[i]);
    core.setMaxJointVelocity(inboundJoint.maxJointVelocity[i]);
```

`PxSetJointData()` copies the limits per axis (`NpImmediateMode.cpp:1336`); the creation is where they get lost. Immediate-mode stepping calls `computeUnconstrainedVelocitiesInternal()` (`NpImmediateMode.cpp:127` and `136`), which calls `computeLinkStates()` (`DyFeatherstoneForwardDynamic.cpp:1444`).

## Fix

A suggestion (2 files, +3 / -3 lines): read the limit of dof `ind` at the axis `dofIds[ind]`, as the GPU simulation step does (`physx/source/gpuarticulation/src/CUDA/forwardDynamic2.cu:504` and `531`: `joint.maxJointVelocity[dofId]` with `dofId = joint.dofIds[i]`), and use the per-axis setter in immediate mode.

For valid uses nothing changes when a joint's axes share one limit, or when its unlocked axes start at eTWIST. Otherwise the scaling at the start of a step now uses the dof's own limit. When a joint about eSWING2 starts a step above its own limit, for example after `applyCache()`, the whole articulation is scaled. That already happens for joints about eTWIST on the CPU and for every joint on the GPU.

The diff does not change the GPU inverse dynamics kernel (see Notes). The scaling itself carries the comment "Is it really necessary? It is already resolved as an internal constraint." (`DyFeatherstoneArticulation.cpp:3702` and `3915`, `forwardDynamic2.cu:972`). Removing it would also remove the write-back into the caller's cache, but it would change the behaviour of every articulation, so the suggestion keeps it.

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

The program (full source below) builds articulations with a fixed base, gravity -9.81 m/s^2 along Y, no damping and no joint friction. The root is a 0.1 m cube. Every other link is 1 m long and starts horizontal, and every joint is a revolute joint about eSWING2 (rotation about Z). The cases that step run 150 steps of 1/60 s and print the joint angles and speeds every 15 steps:

- **control**: a pendulum with the default limits (100 rad/s on every axis).
- **twist-limited**: the same after `setMaxJointVelocity(eTWIST, 0.5f)`. eTWIST is locked; it has no dof.
- **swing2-limited**: the same after `setMaxJointVelocity(eSWING2, 0.5f)`, the axis the joint turns about.
- **siblings**: two pendulums on the root, A along +X and B along -X, with `setMaxJointVelocity(eTWIST, 0.5f)` on B only. B mirrors A: its angle and speed have the opposite sign.
- **fast-rotor**: no gravity. `setMaxJointVelocity(eSWING2, 1000.0f)` raises the joint's own limit, the link's maximum angular velocity is raised from its default of 50 rad/s, and the joint starts at 200 rad/s.
- **inverse-dynamics**: a two-link chain, joint 2 bent by 1 rad, 3 rad/s on both joints in a cache. `computeCoriolisCompensation()` and `computeJointAcceleration()` with the default limits, then after `setMaxJointVelocity(eTWIST, 0.5f)` on joint 2.
- **immediate-mode**: a joint created with the limits 1, 2, 3, 4, 5 and 6 rad/s on the six axes, read back with `PxGetJointData()`.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| twist-limited | highest speed 0.74 rad/s (control: 5.42 rad/s) | same as control |
| swing2-limited | held at 0.5 rad/s | held at 0.5 rad/s |
| siblings | A and B both creep, at most 0.74 rad/s | A swings like control, B is its mirror image |
| fast-rotor | held at 100 rad/s, eTWIST's default limit | stays at 200 rad/s |
| inverse-dynamics, after the eTWIST limit on joint 2 | Coriolis forces -0.3156 and 0.1052 N m, 1/36 of the values with the default limits (-11.3599 and 3.7866 N m); the joint accelerations change too; the cache holds 0.5 rad/s on both joints afterwards | same results as with the default limits; the cache keeps 3 rad/s |
| immediate-mode | reads back 6 rad/s on every axis | reads back 1 to 6 rad/s |

These cases print the same in all three builds:

```
control
  limits of joint: eTWIST 100 rad/s, eSWING2 100 rad/s
  step   time (s)   joint angle (rad)   joint speed (rad/s)
    15       0.25             -0.4855               -3.5942
    30       0.50             -1.7029               -5.4098
    45       0.75             -2.8209               -3.1600
    60       1.00             -3.1301                0.4715
    75       1.25             -2.5306                4.0045
    90       1.50             -1.2668                5.3284
   105       1.75             -0.2301                2.7093
   120       2.00             -0.0382               -0.9430
   135       2.25             -0.7489               -4.3815
   150       2.50             -2.0422               -5.1692
  => highest speed in 150 steps: joint 5.4200 rad/s

swing2-limited
  limits of joint: eTWIST 100 rad/s, eSWING2 0.5 rad/s
  step   time (s)   joint angle (rad)   joint speed (rad/s)
    15       0.25             -0.1206               -0.5000
    30       0.50             -0.2456               -0.5000
    45       0.75             -0.3706               -0.5000
    60       1.00             -0.4956               -0.5000
    75       1.25             -0.6206               -0.5000
    90       1.50             -0.7456               -0.5000
   105       1.75             -0.8706               -0.5000
   120       2.00             -0.9956               -0.5000
   135       2.25             -1.1206               -0.5000
   150       2.50             -1.2456               -0.5000
  => highest speed in 150 steps: joint 0.5000 rad/s
```

<details>
<summary>Output with PhysX 5.9.0</summary>

```
twist-limited
  limits of joint: eTWIST 0.5 rad/s, eSWING2 100 rad/s
  step   time (s)   joint angle (rad)   joint speed (rad/s)
    15       0.25             -0.1731               -0.7415
    30       0.50             -0.3572               -0.7302
    45       0.75             -0.5374               -0.7116
    60       1.00             -0.7121               -0.6870
    75       1.25             -0.8801               -0.6579
    90       1.50             -1.0403               -0.6260
   105       1.75             -1.1924               -0.5926
   120       2.00             -1.3361               -0.5591
   135       2.25             -1.4715               -0.5264
   150       2.50             -1.5988               -0.4916
  => highest speed in 150 steps: joint 0.7446 rad/s

siblings
  limits of A: eTWIST 100 rad/s, eSWING2 100 rad/s
  limits of B: eTWIST 0.5 rad/s, eSWING2 100 rad/s
  step   time (s)   A angle (rad)   B angle (rad)   A speed (rad/s)   B speed (rad/s)
    15       0.25         -0.1731          0.1731           -0.7415            0.7415
    30       0.50         -0.3572          0.3572           -0.7302            0.7302
    45       0.75         -0.5374          0.5374           -0.7116            0.7116
    60       1.00         -0.7121          0.7121           -0.6870            0.6870
    75       1.25         -0.8801          0.8801           -0.6579            0.6579
    90       1.50         -1.0403          1.0403           -0.6260            0.6260
   105       1.75         -1.1924          1.1924           -0.5926            0.5926
   120       2.00         -1.3361          1.3361           -0.5591            0.5591
   135       2.25         -1.4715          1.4715           -0.5264            0.5264
   150       2.50         -1.5988          1.5988           -0.4916            0.4916
  => highest speed in 150 steps: A 0.7446 rad/s, B 0.7446 rad/s

fast-rotor
  limits of joint: eTWIST 100 rad/s, eSWING2 1000 rad/s
  step   time (s)   joint speed (rad/s)
    15       0.25              100.0000
    30       0.50              100.0000
    45       0.75              100.0000
    60       1.00              100.0000
    75       1.25              100.0000
    90       1.50              100.0000
   105       1.75              100.0000
   120       2.00              100.0000
   135       2.25              100.0000
   150       2.50              100.0000
  => highest speed in 150 steps: joint 100.0000 rad/s

inverse-dynamics
  two-link chain, joint 2 bent by 1 rad; 3 rad/s on both joints in the cache before each call; results for joint 1 and joint 2
  default limits
    computeCoriolisCompensation():  -11.3599    3.7866 N m;      joint velocities in the cache afterwards: 3.0000 3.0000 rad/s
    computeJointAcceleration():       5.0505  -28.3958 rad/s^2;  joint velocities in the cache afterwards: 3.0000 3.0000 rad/s
  setMaxJointVelocity(eTWIST, 0.5) on joint 2
    computeCoriolisCompensation():   -0.3156    0.1052 N m;      joint velocities in the cache afterwards: 0.5000 0.5000 rad/s
    computeJointAcceleration():     -10.8147   11.3122 rad/s^2;  joint velocities in the cache afterwards: 0.5000 0.5000 rad/s

immediate-mode
  given:      1 2 3 4 5 6   (eTWIST eSWING1 eSWING2 eX eY eZ, rad/s)
  read back:  6 6 6 6 6 6
```

</details>

<details>
<summary>Output with the fix</summary>

```
twist-limited
  limits of joint: eTWIST 0.5 rad/s, eSWING2 100 rad/s
  step   time (s)   joint angle (rad)   joint speed (rad/s)
    15       0.25             -0.4855               -3.5942
    30       0.50             -1.7029               -5.4098
    45       0.75             -2.8209               -3.1600
    60       1.00             -3.1301                0.4715
    75       1.25             -2.5306                4.0045
    90       1.50             -1.2668                5.3284
   105       1.75             -0.2301                2.7093
   120       2.00             -0.0382               -0.9430
   135       2.25             -0.7489               -4.3815
   150       2.50             -2.0422               -5.1692
  => highest speed in 150 steps: joint 5.4200 rad/s

siblings
  limits of A: eTWIST 100 rad/s, eSWING2 100 rad/s
  limits of B: eTWIST 0.5 rad/s, eSWING2 100 rad/s
  step   time (s)   A angle (rad)   B angle (rad)   A speed (rad/s)   B speed (rad/s)
    15       0.25         -0.4855          0.4855           -3.5942            3.5942
    30       0.50         -1.7029          1.7029           -5.4098            5.4098
    45       0.75         -2.8209          2.8209           -3.1600            3.1600
    60       1.00         -3.1301          3.1301            0.4715           -0.4715
    75       1.25         -2.5306          2.5306            4.0045           -4.0045
    90       1.50         -1.2668          1.2668            5.3284           -5.3284
   105       1.75         -0.2301          0.2301            2.7093           -2.7093
   120       2.00         -0.0382          0.0382           -0.9430            0.9430
   135       2.25         -0.7489          0.7489           -4.3815            4.3815
   150       2.50         -2.0422          2.0422           -5.1692            5.1692
  => highest speed in 150 steps: A 5.4200 rad/s, B 5.4200 rad/s

fast-rotor
  limits of joint: eTWIST 100 rad/s, eSWING2 1000 rad/s
  step   time (s)   joint speed (rad/s)
    15       0.25              199.9999
    30       0.50              199.9999
    45       0.75              199.9998
    60       1.00              199.9999
    75       1.25              199.9998
    90       1.50              199.9999
   105       1.75              199.9999
   120       2.00              199.9999
   135       2.25              199.9999
   150       2.50              200.0000
  => highest speed in 150 steps: joint 200.0000 rad/s

inverse-dynamics
  two-link chain, joint 2 bent by 1 rad; 3 rad/s on both joints in the cache before each call; results for joint 1 and joint 2
  default limits
    computeCoriolisCompensation():  -11.3599    3.7866 N m;      joint velocities in the cache afterwards: 3.0000 3.0000 rad/s
    computeJointAcceleration():       5.0505  -28.3958 rad/s^2;  joint velocities in the cache afterwards: 3.0000 3.0000 rad/s
  setMaxJointVelocity(eTWIST, 0.5) on joint 2
    computeCoriolisCompensation():  -11.3599    3.7866 N m;      joint velocities in the cache afterwards: 3.0000 3.0000 rad/s
    computeJointAcceleration():       5.0505  -28.3958 rad/s^2;  joint velocities in the cache afterwards: 3.0000 3.0000 rad/s

immediate-mode
  given:      1 2 3 4 5 6   (eTWIST eSWING1 eSWING2 eX eY eZ, rad/s)
  read back:  1 2 3 4 5 6
```

</details>

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name; without arguments all cases run.

<details>
<summary>Source</summary>

```cpp
// A joint's maximum velocity is stored per axis, but two CPU functions look it up by dof index.
// setMaxJointVelocity(axis, v) stores one limit per axis (eTWIST .. eZ), and the solver's velocity limit reads it per axis. computeLinkStates()
// (every CPU simulation step) and computeLinkVelocities() with scratch data (computeCoriolisCompensation(), computeJointAcceleration() and the
// deprecated computeLambda()) read maxJointVelocity[dof] instead, where dof counts the joint's unlocked axes from 0: a revolute joint about
// eSWING2 gets eTWIST's limit there. Both compute ratio = min(1, limit / |speed|) over every dof of the articulation and multiply every joint
// velocity by it.
// Immediate mode creates the joint with the eZ value of PxArticulationJointDataRC::maxJointVelocity[] on every axis.
//
// Every joint below is a revolute joint about Z (eSWING2, its only unlocked axis) with a 1 m link that starts horizontal. Fixed base,
// gravity -9.81 m/s^2 along Y, no damping, no joint friction. Cases (arguments: the names of the cases to run; default: all):
//   control            one pendulum, default limits (100 rad/s on every axis)
//   twist-limited      the same after setMaxJointVelocity(eTWIST, 0.5): eTWIST is locked, it has no dof
//   swing2-limited     the same after setMaxJointVelocity(eSWING2, 0.5): the axis the joint turns about
//   siblings           two pendulums on the root, A along +X and B along -X; setMaxJointVelocity(eTWIST, 0.5) on B only
//   fast-rotor         no gravity; setMaxJointVelocity(eSWING2, 1000) raises the joint's own limit; started at 200 rad/s
//   inverse-dynamics   a two-link chain, joint 2 bent by 1 rad, with 3 rad/s on both joints in a cache: computeCoriolisCompensation() and
//                      computeJointAcceleration(), with default limits and after setMaxJointVelocity(eTWIST, 0.5) on joint 2
//   immediate-mode     a joint created with the limits 1 to 6 rad/s on the six axes, read back with PxGetJointData()
// The cases that step run 150 steps of 1/60 s and print the joint angles and speeds every 15 steps.
#include "PxPhysicsAPI.h"
#include "PxImmediateMode.h"
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct PrintingErrorCallback : PxErrorCallback
{
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static PrintingErrorCallback gErrors;
static PxPhysics* gPhysics;
static PxDefaultCpuDispatcher* gDispatcher;
static PxMaterial* gMaterial;

// A new scene with a fixed-base articulation whose root is a 0.1 m cube at (0, 3, 0). Returns the root; the case adds the other links.
static PxArticulationLink* createRoot(PxScene*& scene, const PxVec3& gravity)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = gravity;
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    scene = gPhysics->createScene(desc);
    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxVec3(0.0f, 3.0f, 0.0f)));
    PxRigidActorExt::createExclusiveShape(*root, PxBoxGeometry(0.05f, 0.05f, 0.05f), *gMaterial);
    PxRigidBodyExt::setMassAndUpdateInertia(*root, 1.0f);
    return root;
}

// A 1 m link that points along +X (side 1) or -X (side -1) from its joint. The joint is at pivotInParent in the parent's frame and turns
// about Z.
static PxArticulationJointReducedCoordinate* addLink(PxArticulationLink& parent, const PxVec3& pivotInParent, PxReal side)
{
    const PxVec3 pivot = parent.getGlobalPose().transform(pivotInParent);
    PxArticulationLink* link = parent.getArticulation().createLink(&parent, PxTransform(pivot + PxVec3(0.5f * side, 0.0f, 0.0f)));
    PxRigidActorExt::createExclusiveShape(*link, PxBoxGeometry(0.5f, 0.05f, 0.05f), *gMaterial);
    PxRigidBodyExt::setMassAndUpdateInertia(*link, 1.0f);
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);   // about Z
    joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    joint->setParentPose(PxTransform(pivotInParent));
    joint->setChildPose(PxTransform(PxVec3(-0.5f * side, 0.0f, 0.0f)));
    return joint;
}

// Prints the limits of the joints, steps 150 times (1/60 s each) and prints every 15 steps the angle (unless angles is false) and the speed of
// each joint, then the highest speed of each joint.
static void step(PxScene& scene, PxArticulationJointReducedCoordinate* const* joints, const char* const* names, int count, bool angles)
{
    for (int i = 0; i < count; ++i)
        printf("  limits of %s: eTWIST %g rad/s, eSWING2 %g rad/s\n", names[i], joints[i]->getMaxJointVelocity(PxArticulationAxis::eTWIST),
            joints[i]->getMaxJointVelocity(PxArticulationAxis::eSWING2));
    printf("  step   time (s)");
    for (int i = 0; angles && i < count; ++i)
        printf("   %s angle (rad)", names[i]);
    for (int i = 0; i < count; ++i)
        printf("   %s speed (rad/s)", names[i]);
    printf("\n");
    PxReal highest[2] = { 0.0f, 0.0f };
    for (int s = 1; s <= 150; ++s)
    {
        scene.simulate(1.0f / 60.0f);
        scene.fetchResults(true);
        for (int i = 0; i < count; ++i)
            highest[i] = PxMax(highest[i], PxAbs(joints[i]->getJointVelocity(PxArticulationAxis::eSWING2)));
        if (s % 15 != 0)
            continue;
        printf("  %4d   %8.2f", s, s / 60.0f);
        for (int i = 0; angles && i < count; ++i)
            printf("   %*.4f", int(strlen(names[i])) + 12, joints[i]->getJointPosition(PxArticulationAxis::eSWING2));
        for (int i = 0; i < count; ++i)
            printf("   %*.4f", int(strlen(names[i])) + 14, joints[i]->getJointVelocity(PxArticulationAxis::eSWING2));
        printf("\n");
    }
    printf("  => highest speed in 150 steps:");
    for (int i = 0; i < count; ++i)
        printf("%s %s %.4f rad/s", i ? "," : "", names[i], highest[i]);
    printf("\n\n");
}

static void pendulum(const char* name)
{
    printf("%s\n", name);
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    if (!strcmp(name, "twist-limited"))
        joint->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    else if (!strcmp(name, "swing2-limited"))
        joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    scene->addArticulation(root->getArticulation());
    const char* names[] = { "joint" };
    step(*scene, &joint, names, 1, true);
    scene->release();
}

static void siblings()
{
    printf("siblings\n");
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joints[] = { addLink(*root, PxVec3(0.0f), 1.0f), addLink(*root, PxVec3(0.0f), -1.0f) };
    joints[1]->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    scene->addArticulation(root->getArticulation());
    const char* names[] = { "A", "B" };   // B mirrors A: its angle and speed have the opposite sign
    step(*scene, joints, names, 2, true);
    scene->release();
}

static void fastRotor()
{
    printf("fast-rotor\n");
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 1000.0f);
    joint->getChildArticulationLink().setMaxAngularVelocity(1000.0f);   // the link's own cap, 50 rad/s by default
    scene->addArticulation(root->getArticulation());
    joint->setJointVelocity(PxArticulationAxis::eSWING2, 200.0f);
    const char* names[] = { "joint" };
    step(*scene, &joint, names, 1, false);
    scene->release();
}

static void inverseDynamics()
{
    printf("inverse-dynamics\n");
    printf("  two-link chain, joint 2 bent by 1 rad; 3 rad/s on both joints in the cache before each call; results for joint 1 and joint 2\n");
    for (int limited = 0; limited < 2; ++limited)
    {
        PxScene* scene;
        PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
        PxArticulationJointReducedCoordinate* j1 = addLink(*root, PxVec3(0.0f), 1.0f);
        PxArticulationJointReducedCoordinate* j2 = addLink(j1->getChildArticulationLink(), PxVec3(0.5f, 0.0f, 0.0f), 1.0f);
        if (limited)
            j2->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
        PxArticulationReducedCoordinate& art = root->getArticulation();
        scene->addArticulation(art);
        PxArticulationCache* cache = art.createCache();
        // every joint has one dof; the dofs are in the order of the links' low-level indices, and the root (index 0) has none
        const PxU32 d1 = j1->getChildArticulationLink().getLinkIndex() - 1, d2 = j2->getChildArticulationLink().getLinkIndex() - 1;
        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointPosition[d2] = 1.0f;   // a straight chain has no Coriolis or centrifugal forces
        art.applyCache(*cache, PxArticulationCacheFlag::ePOSITION);
        art.commonInit();
        printf("  %s\n", limited ? "setMaxJointVelocity(eTWIST, 0.5) on joint 2" : "default limits");

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeCoriolisCompensation(*cache);
        printf("    computeCoriolisCompensation(): %9.4f %9.4f N m;      joint velocities in the cache afterwards: %.4f %.4f rad/s\n",
            cache->coriolisForce[d1], cache->coriolisForce[d2], cache->jointVelocity[d1], cache->jointVelocity[d2]);

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);   // joint forces 0
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeJointAcceleration(*cache);
        printf("    computeJointAcceleration():    %9.4f %9.4f rad/s^2;  joint velocities in the cache afterwards: %.4f %.4f rad/s\n",
            cache->jointAcceleration[d1], cache->jointAcceleration[d2], cache->jointVelocity[d1], cache->jointVelocity[d2]);
        cache->release();
        scene->release();
    }
    printf("\n");
}

static void immediateMode()
{
    using namespace immediate;
    printf("immediate-mode\n");
    PxArticulationDataRC data;
    data.flags = PxArticulationFlag::eFIX_BASE;
    PxArticulationCookie cookie = PxBeginCreateArticulationRC(data);
    PxArticulationLinkDataRC rootData;
    PxArticulationLinkCookie rootCookie = PxAddArticulationLink(cookie, NULL, rootData);
    PxArticulationLinkDataRC linkData;   // every axis locked
    linkData.pose = PxTransform(PxVec3(1.0f, 0.0f, 0.0f));
    PxArticulationJointDataRC& joint = linkData.inboundJoint;
    joint.type = PxArticulationJointType::eREVOLUTE;
    joint.motion[PxArticulationAxis::eSWING2] = PxArticulationMotion::eFREE;
    joint.parentPose = PxTransform(PxVec3(0.5f, 0.0f, 0.0f));
    joint.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f));
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
        joint.maxJointVelocity[i] = PxReal(i + 1);
    PxAddArticulationLink(cookie, &rootCookie, linkData);
    PxArticulationLinkHandle handles[2];
    const PxArticulationHandle articulation = PxEndCreateArticulationRC(cookie, handles, 2);
    PxArticulationJointDataRC read;
    if (articulation && PxGetJointData(handles[1], read))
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
        PxReleaseArticulation(articulation);
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    gMaterial = gPhysics->createMaterial(0.5f, 0.5f, 0.0f);
    const char* cases[] = { "control", "twist-limited", "swing2-limited", "siblings", "fast-rotor", "inverse-dynamics", "immediate-mode" };
    for (const char* name : cases)
    {
        bool wanted = argc < 2;
        for (int i = 1; i < argc; ++i)
            wanted = wanted || !strcmp(argv[i], name);
        if (!wanted)
            continue;
        if (!strcmp(name, "siblings"))
            siblings();
        else if (!strcmp(name, "fast-rotor"))
            fastRotor();
        else if (!strcmp(name, "inverse-dynamics"))
            inverseDynamics();
        else if (!strcmp(name, "immediate-mode"))
            immediateMode();
        else
            pendulum(name);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- In twist-limited the printed speed is above 0.5 rad/s: `computeLinkStates()` scales the joint velocity down at the start of the step, and gravity adds to it within the step.
- swing2-limited prints the same in both builds because the solver's velocity limit, which reads the right axis, already holds the speed at exactly 0.5 rad/s, so the scaling at the start of the step has nothing to do. With PhysX 5.9.0 a joint is held by two limits: its own axis's in the solver, and another axis's in `computeLinkStates()`.
- The Coriolis forces with the default limits are what the textbook formula for a planar two-link arm gives (mass of link 2 1 kg, link 1 1 m long, centre of link 2 0.5 m from its joint, joint 2 at 1 rad, both speeds 3 rad/s): -0.5 * sin(1) * (2 * 3 * 3 + 3^2) = -11.36 N m for joint 1 and 0.5 * sin(1) * 3^2 = 3.79 N m for joint 2.
- The GPU inverse dynamics kernel `computeArtiCentrifugalForces()` reads the limit by dof index too (`physx/source/gpuarticulation/src/CUDA/inverseDynamic.cu:707`); the same change there would read `arti.joints[link].maxJointVelocity[arti.joints[link].dofIds[dof]]`. From reading the code, it also caps each dof with `PxMin(jointVelocity, maxJointVelocity)` (709), without `PxAbs`, so a negative speed is never capped. We build and test the CPU library only.
- The deprecated `getMaxJointVelocity()` is documented as the limit "enforced for all axes" (`physx/include/PxArticulationJointReducedCoordinate.h:384`), but it returns the eTWIST axis's value (`physx/source/simulationcontroller/include/ScArticulationJointCore.h:92`). Once the axes have different limits, that is the eTWIST axis's limit only. The fix does not change this.
