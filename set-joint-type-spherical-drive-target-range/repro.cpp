// A revolute joint takes drive targets up to 2 Pi (setDriveTarget() checks [-2 Pi, 2 Pi] in checked builds). A spherical joint's drive targets
// must be in [-Pi, Pi]: its joint positions are read from the link orientation and always fall in that range. setJointType() keeps the drive
// targets and the joint positions the joint had, without a check in any build. A revolute joint held at 4 rad by its drive, then made spherical
// while the articulation is out of the scene, reads -2.2832 rad (the same orientation) once it moves again, and its drive pulls it a full
// turn towards 4 rad.
// The articulation: a fixed base and one link 1 m long along x (no shape, 1 kg, centre of mass in the middle) on a joint about z at its -x end,
// no gravity, no damping, no joint friction; a drive on that axis (stiffness 50 N m/rad, damping 10 N m s/rad) with a target of 4 rad. The
// joint is put at 4 rad through a cache and steps 60 times; then the articulation is removed from the scene and added back, and steps 120
// times (2 s).
//   revolute   nothing changed while it is out of the scene
//   spherical  setJointType(eSPHERICAL) while it is out of the scene (the joint keeps its one free axis, about z)
// "<program> --csv <case> <file>" writes the link pose at every step after the round trip instead (for the animation).
#include "PxPhysicsAPI.h"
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
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;
static const PxReal kDt = 1.0f / 60.0f;

static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat d = a.getConjugate() * b;
    return 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w));
}

static void step(PxScene* scene)
{
    scene->simulate(kDt);
    scene->fetchResults(true);
}

static void run(const char* name, FILE* csv)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    PxScene* scene = gPhysics->createScene(desc);

    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setSleepThreshold(0.0f);
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxIdentity));
    root->setMass(1.0f);
    root->setMassSpaceInertiaTensor(PxVec3(0.1f));
    PxArticulationLink* link = art->createLink(root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    link->setMass(1.0f);
    link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);
    joint->setFrictionParams(PxArticulationAxis::eSWING2, PxJointFrictionParams(0.0f, 0.0f, 0.0f));
    joint->setFrictionCoefficient(0.0f);
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
    joint->setDriveParams(PxArticulationAxis::eSWING2, PxArticulationDrive(50.0f, 10.0f, PX_MAX_F32, PxArticulationDriveType::eFORCE));
    joint->setDriveTarget(PxArticulationAxis::eSWING2, 4.0f);
    scene->addArticulation(*art);

    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
    cache->jointPosition[0] = 4.0f;
    art->applyCache(*cache, PxArticulationCacheFlag::ePOSITION);
    for (int s = 0; s < 60; ++s)
        step(scene);
    const PxQuat before = link->getGlobalPose().q;

    const int errorsBefore = gErrors.count;
    scene->removeArticulation(*art);
    if (!strcmp(name, "spherical"))
        joint->setJointType(PxArticulationJointType::eSPHERICAL);
    scene->addArticulation(*art);
    cache->release();
    cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
    const PxReal readdPosition = cache->jointPosition[0], readdTarget = joint->getDriveTarget(PxArticulationAxis::eSWING2);

    PxReal largest = 0.0f, position = 0.0f;
    if (csv)
        fprintf(csv, "step,x,y,hx,hy,q,target\n");
    for (int s = 1; s <= 120; ++s)
    {
        step(scene);
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
        position = cache->jointPosition[0];
        largest = PxMax(largest, angleBetween(before, link->getGlobalPose().q));
        if (csv)
        {
            const PxTransform p = link->getGlobalPose();
            const PxVec3 a = p.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
            fprintf(csv, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, p.p.x, p.p.y, a.x, a.y, position, readdTarget);
        }
    }
    if (!csv)
    {
        printf("%s\n", name);
        printf("  type %s; right after addArticulation() the joint position reads %.4f rad and the drive target %.4f rad; %d PhysX error(s)\n",
            joint->getJointType() == PxArticulationJointType::eSPHERICAL ? "spherical" : "revolute", readdPosition, readdTarget, gErrors.count - errorsBefore);
        printf("  in the next 120 steps the link turned up to %.4f rad away from its orientation before the round trip (expected 0); joint position at the end %.4f rad\n\n",
            largest, position);
    }
    cache->release();
    art->release();
    scene->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        run(argv[2], f);
        fclose(f);
    }
    else
    {
        run("revolute", NULL);
        run("spherical", NULL);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
