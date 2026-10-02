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
