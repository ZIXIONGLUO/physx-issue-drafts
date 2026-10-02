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
