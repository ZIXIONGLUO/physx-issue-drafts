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
