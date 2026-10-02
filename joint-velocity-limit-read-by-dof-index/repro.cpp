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
