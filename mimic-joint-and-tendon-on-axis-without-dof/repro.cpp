// A mimic joint or a fixed tendon joint that names an axis without a degree of freedom.
// A locked axis has no dof. Its entry in the joint's invDofIds table is still 0xff if the axis was never free, or its old dof index if it was
// free before (configureJointDofs only writes the free axes). The solver uses the entry as a dof index without a check.
// The public API gets there in three ways, all accepted by PhysX 5.9.0:
//   mimic-locked        createMimicJoint() on a locked axis
//   tendon-locked       createTendonJoint() on a locked axis
//   mimic-locked-later  a valid mimic joint; the articulation leaves the scene, setMotion() locks the coupled axis, it comes back
// The articulation: fixed base, no gravity, no damping, no joint friction, two revolute joints about X (twist free, every other axis locked), both started at
// 1 rad/s. "control" is the same articulation without a mimic joint or tendon. The program steps 60 times (0.02 s each) and prints the joint
// positions and speeds every 10 steps.
// "<program> --csv <case> <file>" writes the case's link positions at every step instead (for the animation).
#include "PxPhysicsAPI.h"
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct CountingErrorCallback : PxErrorCallback
{
    int count = 0;
    bool print = true;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        if (print)
            printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static CountingErrorCallback gErrors;

static PxArticulationLink* addLink(PxArticulationReducedCoordinate* art, PxArticulationLink* parent, const PxVec3& pos, PxMaterial& mat)
{
    PxArticulationLink* link = art->createLink(parent, PxTransform(pos));
    PxRigidActorExt::createExclusiveShape(*link, PxBoxGeometry(0.05f, 0.25f, 0.05f), mat);
    PxRigidBodyExt::setMassAndUpdateInertia(*link, 1.0f);
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    if (parent)
    {
        PxArticulationJointReducedCoordinate* j = link->getInboundJoint();
        j->setJointType(PxArticulationJointType::eREVOLUTE);   // about X
        j->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
        j->setFrictionParams(PxArticulationAxis::eTWIST, PxJointFrictionParams(0.0f, 0.0f, 0.0f));   // no joint friction
        j->setFrictionCoefficient(0.0f);                                                              // and the deprecated coefficient (default 0.05)
        j->setParentPose(PxTransform(PxVec3(0.0f, -0.25f, 0.0f)));
        j->setChildPose(PxTransform(PxVec3(0.0f, 0.25f, 0.0f)));
    }
    return link;
}

static void run(PxPhysics& physics, const char* name, FILE* csv)
{
    if (!csv)
        printf("%s\n", name);
    PxSceneDesc desc(physics.getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    PxScene* scene = physics.createScene(desc);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);

    PxArticulationReducedCoordinate* art = physics.createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    art->setSleepThreshold(0.0f);
    PxArticulationLink* root = addLink(art, NULL, PxVec3(0.0f, 3.0f, 0.0f), *mat);
    PxArticulationLink* l1 = addLink(art, root, PxVec3(0.0f, 2.5f, 0.0f), *mat);
    PxArticulationLink* l2 = addLink(art, l1, PxVec3(0.0f, 2.0f, 0.0f), *mat);
    PxArticulationJointReducedCoordinate* j1 = l1->getInboundJoint();
    PxArticulationJointReducedCoordinate* j2 = l2->getInboundJoint();

    const int errorsBefore = gErrors.count;
    const char* setup = "no mimic joint or tendon";
    if (!strcmp(name, "mimic-locked"))
        setup = art->createMimicJoint(*j1, PxArticulationAxis::eSWING1, *j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f)   // j1's eSWING1 is locked
            ? "createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned a mimic joint" : "createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned NULL";
    else if (!strcmp(name, "tendon-locked"))
    {
        PxArticulationFixedTendon* tendon = art->createFixedTendon();
        tendon->setStiffness(10.0f);
        PxArticulationTendonJoint* t0 = tendon->createTendonJoint(NULL, PxArticulationAxis::eTWIST, 1.0f, 1.0f, l1);       // tendon root
        setup = tendon->createTendonJoint(t0, PxArticulationAxis::eSWING1, 1.0f, 1.0f, l2)                                    // j2's eSWING1 is locked
            ? "createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint" : "createTendonJoint(on l2, eSWING1 (locked)) returned NULL";
    }
    else if (!strcmp(name, "mimic-locked-later"))
        art->createMimicJoint(*j1, PxArticulationAxis::eTWIST, *j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);                  // valid
    scene->addArticulation(*art);
    if (!strcmp(name, "mimic-locked-later"))
    {
        scene->removeArticulation(*art);
        j1->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eLOCKED);   // the axis the mimic joint couples
        setup = j1->getMotion(PxArticulationAxis::eTWIST) == PxArticulationMotion::eLOCKED
            ? "setMotion(j1 eTWIST, eLOCKED) was applied" : "setMotion(j1 eTWIST, eLOCKED) was not applied";
        scene->addArticulation(*art);
    }
    if (!csv)
        printf("  setup: %s; %d PhysX error(s)\n", setup, gErrors.count - errorsBefore);

    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    for (PxU32 i = 0; i < art->getDofs(); ++i)
        cache->jointVelocity[i] = 1.0f;
    art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);

    if (!csv)
        printf("  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)\n");
    bool allFinite = true;
    for (int step = 1; step <= 60; ++step)
    {
        scene->simulate(0.02f);
        scene->fetchResults(true);
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
        const PxU32 dofs = art->getDofs();
        for (PxU32 i = 0; i < dofs; ++i)
            allFinite = allFinite && std::isfinite(cache->jointPosition[i]) && std::isfinite(cache->jointVelocity[i]);
        const PxReal q1 = dofs > 1 ? cache->jointPosition[0] : 0.0f, q2 = cache->jointPosition[dofs - 1];
        const PxReal v1 = dofs > 1 ? cache->jointVelocity[0] : 0.0f, v2 = cache->jointVelocity[dofs - 1];
        if (csv)
        {
            const PxVec3 p1 = l1->getGlobalPose().p, p2 = l2->getGlobalPose().p;
            const PxVec3 a1 = l1->getGlobalPose().q.rotate(PxVec3(0.0f, 0.25f, 0.0f)), a2 = l2->getGlobalPose().q.rotate(PxVec3(0.0f, 0.25f, 0.0f));
            fprintf(csv, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", step, p1.y, p1.z, a1.y, a1.z, p2.y, p2.z, a2.y, a2.z, v1, v2);
        }
        else if (step % 10 == 0)
            printf("  %4d   %13.4f   %13.4f   %15.4f   %15.4f\n", step, q1, q2, v1, v2);
    }
    if (!csv)
        printf("  => %s after 60 steps\n\n", allFinite ? "all finite" : "NOT finite");
    cache->release();
    scene->release();
    dispatcher->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        gErrors.print = false;
        fprintf(f, "step,l1y,l1z,l1hy,l1hz,l2y,l2z,l2hy,l2hz,v1,v2\n");
        run(*physics, argv[2], f);
        fclose(f);
    }
    else
    {
        run(*physics, "control", NULL);
        run(*physics, "mimic-locked", NULL);
        run(*physics, "tendon-locked", NULL);
        run(*physics, "mimic-locked-later", NULL);
    }
    physics->release();
    foundation->release();
    return 0;
}
