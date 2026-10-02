// A revolute joint takes drive targets up to 2 Pi (setDriveTarget() checks [-2 Pi, 2 Pi] in debug and checked builds). A spherical joint's
// drive targets must be in [-Pi, Pi]: its joint positions are computed from the link orientation and always fall in that range, and with one
// unlocked axis its drive works on the difference between target and position. setJointType() keeps the drive targets and joint positions
// the joint had, without a check in any build.
// The articulation: a fixed base and one link 1 m long along x (no shape, 1 kg, centre of mass in the middle) on a joint about z at its -x
// end, no gravity, no damping, no joint friction; a drive on that axis (stiffness 50 N m/rad, damping 10 N m s/rad) with a target of 4 rad.
// The joint is created at 4 rad and steps 60 times; then the articulation is removed from the scene and added back, and steps 120 times (2 s).
//   revolute              nothing changed while it is out of the scene
//   spherical             setJointType(eSPHERICAL) while it is out of the scene (the joint keeps its one unlocked axis, about z)
//   spherical-2dofs       the same, and eSWING1 unlocked too
//   spherical-from-start  the joint is spherical from the start, with the same one unlocked axis, and nothing changed while it is out of the
//                         scene; release builds accept the target and position of 4 rad (debug and checked builds refuse them with an error)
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
    const PxReal readdPosition = joint->getJointPosition(PxArticulationAxis::eSWING2), readdTarget = joint->getDriveTarget(PxArticulationAxis::eSWING2);

    PxQuat previous = link->getGlobalPose().q;
    PxReal turned = 0.0f, firstPosition = 0.0f;
    for (int s = 1; s <= 120; ++s)
    {
        step(scene);
        const PxQuat q = link->getGlobalPose().q;
        turned += angleBetween(previous, q);   // a step turns the link by less than Pi
        previous = q;
        if (s == 1)
            firstPosition = joint->getJointPosition(PxArticulationAxis::eSWING2);
    }
    printf("%s\n", name);
    printf("  right after addArticulation() the joint position reads %.4f rad and the drive target %.4f rad; after one step the position reads %.4f rad\n",
        readdPosition, readdTarget, firstPosition);
    printf("  in the next 120 steps (2 s) the link turned %.4f rad in total (%.2f turns; expected 0); joint position at the end %.4f rad\n\n", turned,
        turned / PxTwoPi, joint->getJointPosition(PxArticulationAxis::eSWING2));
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
