# Articulations: the CPU step reads a joint's maximum velocity by dof index, so a joint gets the limit of another axis

## Summary

`setMaxJointVelocity(axis, v)` stores one limit per axis, and the solver reads it per axis. But at every CPU step, `computeLinkStates()` reads it by dof index: a revolute joint about eSWING2 has one dof, number 0, so it gets the limit of eTWIST. That function also scales every joint velocity of the articulation by the smallest ratio of limit to speed, so one wrong limit slows down the whole articulation. Three inverse dynamics queries do the same, and immediate mode puts the eZ axis's limit on every axis.

This only matters when a joint's axes have different limits, which is what per-axis limits (new in 5.6.0) are for. The GPU step reads them per axis.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

Pendulums on revolute joints about eSWING2 (Z) swing under gravity; the grey ones behind them have no limits set. Watch the first second:

- Row 1, a pendulum with a 0.5 rad/s limit on its locked eTWIST axis. Left (PhysX 5.9.0): it creeps and never exceeds 0.75 rad/s. Right (with the fix): it swings like the grey one.
- Row 2, two pendulums A and B on the same base, with that limit on B only. Left: A creeps too, although nothing was set on it. Right: both swing like the grey pair.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

## Cause

Line numbers are at `517a0073`.

- The limit is stored per axis (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:266`), and the solver's velocity limit reads it per axis (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2445`, `2522`).
- `computeLinkStates()` reads `maxJointVelocity[ind]`, where `ind` counts the joint's dofs, then scales every joint velocity by the smallest ratio and writes them back (`DyFeatherstoneArticulation.cpp:3711-3716`, `3779-3781`). The axis of dof `ind` is `dofIds[ind]`.
- `computeLinkVelocities()` with scratch data does the same (3927, 3959-3962). `computeCoriolisCompensation()`, `computeJointAcceleration()` and the deprecated `computeLambda()` call it with the caller's joint velocities, so they also change the velocities in the caller's cache.
- In immediate mode, `initJointCore()` calls the all-axes setter once per axis (`physx/source/immediatemode/src/NpImmediateMode.cpp:892`), so the last axis's value ends up on every axis.

## Fix

A suggestion (2 files, +3 / -3 lines): read the limit of dof `ind` at its axis `dofIds[ind]`, as the GPU step does (`physx/source/gpuarticulation/src/CUDA/forwardDynamic2.cu:504`, `531`), and use the per-axis setter in immediate mode.

- Nothing changes for joints whose axes share one limit, or whose unlocked axes start at eTWIST.
- The scaling itself stays. Its comment asks "Is it really necessary? It is already resolved as an internal constraint." (`DyFeatherstoneArticulation.cpp:3702`), but removing it would change every articulation.
- Not changed: the GPU inverse dynamics kernel reads the limit by dof index too (`physx/source/gpuarticulation/src/CUDA/inverseDynamic.cu:707`).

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

The program below runs each pendulum case for 2.5 s and prints the highest joint speed; the other two cases print the inverse dynamics results and the limits read back.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| pendulum, no limits set | 5.42 rad/s | the same |
| limit on its locked eTWIST axis | 0.74 rad/s | 5.42 rad/s |
| limit on its own eSWING2 axis | 0.50 rad/s | the same |
| two pendulums, limit on B's locked eTWIST | both 0.74 rad/s | both 5.42 rad/s |
| started at 200 rad/s, own limit 1000 rad/s | 100 rad/s | 200 rad/s |
| Coriolis force, limit on joint 2's locked axis | -0.32 / 0.11 N m | -11.36 / 3.79 N m, as without the limit |
| immediate mode, limits 1 to 6 rad/s read back | 6 on every axis | 1 to 6 |

Output with PhysX 5.9.0:

```
control           highest speed 5.42 rad/s (it swings freely)
twist-limited     highest speed 0.74 rad/s (expected as in control: eTWIST is locked)
swing2-limited    highest speed 0.50 rad/s (expected 0.50: the limit of the axis it turns about)
siblings          highest speeds A 0.74 rad/s, B 0.74 rad/s (expected both as in control: only B has a limit, on its locked eTWIST)
fast-rotor        highest speed 100.00 rad/s (expected 200.00: it starts at 200 rad/s and nothing slows it)
inverse-dynamics  default limits:        Coriolis force -11.3599   3.7866 N m, joint accelerations   5.0505 -28.3958 rad/s^2
                  eTWIST 0.5 on joint 2: Coriolis force  -0.3156   0.1052 N m, joint accelerations -10.8147  11.3122 rad/s^2 (expected the same)
immediate-mode    limits given 1 2 3 4 5 6 rad/s, read back 6 6 6 6 6 6 rad/s (expected the same; eTWIST to eZ)
```

Output with the fix:

```
control           highest speed 5.42 rad/s (it swings freely)
twist-limited     highest speed 5.42 rad/s (expected as in control: eTWIST is locked)
swing2-limited    highest speed 0.50 rad/s (expected 0.50: the limit of the axis it turns about)
siblings          highest speeds A 5.42 rad/s, B 5.42 rad/s (expected both as in control: only B has a limit, on its locked eTWIST)
fast-rotor        highest speed 200.00 rad/s (expected 200.00: it starts at 200 rad/s and nothing slows it)
inverse-dynamics  default limits:        Coriolis force -11.3599   3.7866 N m, joint accelerations   5.0505 -28.3958 rad/s^2
                  eTWIST 0.5 on joint 2: Coriolis force -11.3599   3.7866 N m, joint accelerations   5.0505 -28.3958 rad/s^2 (expected the same)
immediate-mode    limits given 1 2 3 4 5 6 rad/s, read back 1 2 3 4 5 6 rad/s (expected the same; eTWIST to eZ)
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name; without arguments all cases run.

<details>
<summary>Source</summary>

```cpp
// setMaxJointVelocity(axis, v) stores one limit per axis, but the CPU step and three inverse dynamics queries read it by dof index, so a
// revolute joint about eSWING2 gets eTWIST's limit. Every joint below is a revolute joint about Z (eSWING2) with a 1 m link that starts
// horizontal; fixed base, gravity, no damping, no joint friction. Cases (arguments: the names of the cases to run; default: all):
//   control            a pendulum with the default limits (100 rad/s on every axis)
//   twist-limited      the same after setMaxJointVelocity(eTWIST, 0.5): eTWIST is locked, so nothing should change
//   swing2-limited     the same after setMaxJointVelocity(eSWING2, 0.5): the axis the joint turns about
//   siblings           two pendulums on the same base, setMaxJointVelocity(eTWIST, 0.5) on one of them (B) only
//   fast-rotor         no gravity; eSWING2's limit raised to 1000 rad/s, started at 200 rad/s
//   inverse-dynamics   computeCoriolisCompensation() and computeJointAcceleration() on a two-link chain, joint 2 bent by 1 rad, 3 rad/s on
//                      both joints; with the default limits, and after setMaxJointVelocity(eTWIST, 0.5) on joint 2
//   immediate-mode     a joint created with the limits 1 to 6 rad/s on its six axes, read back with PxGetJointData()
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

// Steps 150 times (1/60 s each) and returns the highest speed of each joint.
static void highestSpeeds(PxScene& scene, PxArticulationJointReducedCoordinate* const* joints, int count, PxReal* highest)
{
    for (int i = 0; i < count; ++i)
        highest[i] = 0.0f;
    for (int s = 1; s <= 150; ++s)
    {
        scene.simulate(1.0f / 60.0f);
        scene.fetchResults(true);
        for (int i = 0; i < count; ++i)
            highest[i] = PxMax(highest[i], PxAbs(joints[i]->getJointVelocity(PxArticulationAxis::eSWING2)));
    }
}

static void pendulum(const char* name)
{
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    const char* expected = "it swings freely";
    if (!strcmp(name, "twist-limited"))
    {
        joint->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
        expected = "expected as in control: eTWIST is locked";
    }
    else if (!strcmp(name, "swing2-limited"))
    {
        joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
        expected = "expected 0.50: the limit of the axis it turns about";
    }
    scene->addArticulation(root->getArticulation());
    PxReal highest;
    highestSpeeds(*scene, &joint, 1, &highest);
    printf("%-17s highest speed %.2f rad/s (%s)\n", name, highest, expected);
    scene->release();
}

static void siblings()
{
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joints[] = { addLink(*root, PxVec3(0.0f), 1.0f), addLink(*root, PxVec3(0.0f), -1.0f) };
    joints[1]->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    scene->addArticulation(root->getArticulation());
    PxReal highest[2];
    highestSpeeds(*scene, joints, 2, highest);
    printf("%-17s highest speeds A %.2f rad/s, B %.2f rad/s (expected both as in control: only B has a limit, on its locked eTWIST)\n",
        "siblings", highest[0], highest[1]);
    scene->release();
}

static void fastRotor()
{
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 1000.0f);
    joint->getChildArticulationLink().setMaxAngularVelocity(1000.0f);   // the link's own cap, 50 rad/s by default
    scene->addArticulation(root->getArticulation());
    joint->setJointVelocity(PxArticulationAxis::eSWING2, 200.0f);
    PxReal highest;
    highestSpeeds(*scene, &joint, 1, &highest);
    printf("%-17s highest speed %.2f rad/s (expected 200.00: it starts at 200 rad/s and nothing slows it)\n", "fast-rotor", highest);
    scene->release();
}

static void inverseDynamics()
{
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

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeCoriolisCompensation(*cache);
        const PxReal coriolis1 = cache->coriolisForce[d1], coriolis2 = cache->coriolisForce[d2];

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);   // joint forces 0
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeJointAcceleration(*cache);
        printf("%-17s %-22s Coriolis force %8.4f %8.4f N m, joint accelerations %8.4f %8.4f rad/s^2%s\n", limited ? "" : "inverse-dynamics",
            limited ? "eTWIST 0.5 on joint 2:" : "default limits:", coriolis1, coriolis2, cache->jointAcceleration[d1], cache->jointAcceleration[d2],
            limited ? " (expected the same)" : "");
        cache->release();
        scene->release();
    }
}

static void immediateMode()
{
    using namespace immediate;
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
        printf("%-17s limits given", "immediate-mode");
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
            printf(" %g", joint.maxJointVelocity[i]);
        printf(" rad/s, read back");
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
            printf(" %g", read.maxJointVelocity[i]);
        printf(" rad/s (expected the same; eTWIST to eZ)\n");
    }
    else
        printf("%-17s the articulation was not created\n", "immediate-mode");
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

- With the eTWIST limit the speed still rises above 0.5 rad/s within a step: the scaling acts at the start of the step, and gravity adds speed during it.
- The Coriolis forces without the limit match the textbook formula for a planar two-link arm: -0.5 sin(1) (2 x 3 x 3 + 3^2) = -11.36 N m for joint 1, and 0.5 sin(1) x 3^2 = 3.79 N m for joint 2.
- The deprecated `getMaxJointVelocity()` is documented as the limit "enforced for all axes", but returns eTWIST's value (`physx/source/simulationcontroller/include/ScArticulationJointCore.h:92`). The fix does not change it.
- We build and test the CPU library only.
