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
