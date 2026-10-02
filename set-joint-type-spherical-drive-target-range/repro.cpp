// A link on a joint about z is driven to 4 rad (no gravity). After 60 steps the articulation is removed from the scene and added back, and
// the program counts how far the link turns in the next 120 steps (2 s). Cases:
//   revolute              a revolute joint, nothing changed
//   spherical             made spherical while out of the scene (it keeps its one unlocked axis, about z)
//   spherical-2dofs       the same, with a second axis unlocked
//   spherical-from-start  spherical from the start, given the 4 rad target directly (release builds accept it, checked builds refuse it)
#include "PxPhysicsAPI.h"
#include <cstdio>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;

static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat d = a.getConjugate() * b;
    return 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w));
}

static void step(PxScene* scene)
{
    scene->simulate(1.0f / 60.0f);
    scene->fetchResults(true);
}

// The articulation at 4 rad after 60 steps, removed from the scene, changed, and added back
static PxArticulationReducedCoordinate* create(bool spherical, bool twoDofs, PxScene*& scene, PxArticulationLink*& link, bool sphericalFromStart = false)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    scene = gPhysics->createScene(desc);

    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setSleepThreshold(0.0f);   // never asleep: after 60 steps at rest it would sleep, and adding it back does not wake it
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxIdentity));
    link = art->createLink(root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(sphericalFromStart ? PxArticulationJointType::eSPHERICAL : PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);
    joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
    joint->setDriveParams(PxArticulationAxis::eSWING2, PxArticulationDrive(50.0f, 10.0f, PX_MAX_F32, PxArticulationDriveType::eFORCE));
    joint->setDriveTarget(PxArticulationAxis::eSWING2, 4.0f);
    joint->setJointPosition(PxArticulationAxis::eSWING2, 4.0f);
    scene->addArticulation(*art);
    for (int s = 0; s < 60; ++s)
        step(scene);

    scene->removeArticulation(*art);
    if (spherical)
        joint->setJointType(PxArticulationJointType::eSPHERICAL);
    if (twoDofs)
        joint->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
    scene->addArticulation(*art);
    return art;
}

static void run(const char* name, bool spherical, bool twoDofs, bool sphericalFromStart = false)
{
    PxScene* scene;
    PxArticulationLink* link;
    PxArticulationReducedCoordinate* art = create(spherical, twoDofs, scene, link, sphericalFromStart);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    const PxReal target = joint->getDriveTarget(PxArticulationAxis::eSWING2);

    PxQuat previous = link->getGlobalPose().q;
    PxReal turned = 0.0f, angle = 0.0f;
    for (int s = 1; s <= 120; ++s)
    {
        step(scene);
        const PxQuat q = link->getGlobalPose().q;
        turned += angleBetween(previous, q);   // a step turns the link by less than Pi
        previous = q;
        if (s == 1)
            angle = joint->getJointPosition(PxArticulationAxis::eSWING2);
    }
    printf("%-21s drive target %7.4f rad, joint angle %7.4f rad: the link turns %.2f times in 2 s (expected 0)\n", name, target, angle,
        turned / PxTwoPi);
    art->release();
    scene->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    run("revolute", false, false);
    run("spherical", true, false);
    run("spherical-2dofs", true, true);
    run("spherical-from-start", false, false, true);
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
