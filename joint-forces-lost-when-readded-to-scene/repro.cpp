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
