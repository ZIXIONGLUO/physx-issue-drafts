// A joint's maximum velocity is stored per axis, but two CPU functions look it up by dof index.
// setMaxJointVelocity(axis, v) stores one limit per axis (eTWIST .. eZ), and the solver's velocity limit reads it per axis. computeLinkStates()
// (every CPU simulation step) and computeLinkVelocities() with scratch data (computeCoriolisCompensation(), computeJointAcceleration() and the
// deprecated computeLambda()) read maxJointVelocity[dof] instead, where dof counts the joint's unlocked axes from 0: a revolute joint about
// eSWING2 gets eTWIST's limit there. Both compute ratio = min(1, limit / |speed|) over every dof of the articulation and multiply every joint
// velocity by it.
// Immediate mode creates the joint with the eZ value of PxArticulationJointDataRC::maxJointVelocity[] on every axis.
//
// Every joint below is a revolute joint about Z (eSWING2, its only unlocked axis) with a 1 m link that starts horizontal. Fixed base,
// gravity -9.81 m/s^2 along Y, no damping, no joint friction. Cases (arguments: the names of the cases to run; default: all):
//   control            one pendulum, default limits (100 rad/s on every axis)
//   twist-limited      the same after setMaxJointVelocity(eTWIST, 0.5): eTWIST is locked, it has no dof
//   swing2-limited     the same after setMaxJointVelocity(eSWING2, 0.5): the axis the joint turns about
//   siblings           two pendulums on the root, A along +X and B along -X; setMaxJointVelocity(eTWIST, 0.5) on B only
//   fast-rotor         no gravity; setMaxJointVelocity(eSWING2, 1000) raises the joint's own limit; started at 200 rad/s
//   inverse-dynamics   a two-link chain, joint 2 bent by 1 rad, with 3 rad/s on both joints in a cache: computeCoriolisCompensation() and
//                      computeJointAcceleration(), with default limits and after setMaxJointVelocity(eTWIST, 0.5) on joint 2
//   immediate-mode     a joint created with the limits 1 to 6 rad/s on the six axes, read back with PxGetJointData()
// The cases that step run 150 steps of 1/60 s and print the joint angles and speeds every 15 steps.
#include "PxPhysicsAPI.h"
#include "PxImmediateMode.h"
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct PrintingErrorCallback : PxErrorCallback
{
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static PrintingErrorCallback gErrors;
static PxPhysics* gPhysics;
static PxDefaultCpuDispatcher* gDispatcher;
static PxMaterial* gMaterial;

// A new scene with a fixed-base articulation whose root is a 0.1 m cube at (0, 3, 0). Returns the root; the case adds the other links.
static PxArticulationLink* createRoot(PxScene*& scene, const PxVec3& gravity)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = gravity;
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    scene = gPhysics->createScene(desc);
    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxVec3(0.0f, 3.0f, 0.0f)));
    PxRigidActorExt::createExclusiveShape(*root, PxBoxGeometry(0.05f, 0.05f, 0.05f), *gMaterial);
    PxRigidBodyExt::setMassAndUpdateInertia(*root, 1.0f);
    return root;
}

// A 1 m link that points along +X (side 1) or -X (side -1) from its joint. The joint is at pivotInParent in the parent's frame and turns
// about Z.
static PxArticulationJointReducedCoordinate* addLink(PxArticulationLink& parent, const PxVec3& pivotInParent, PxReal side)
{
    const PxVec3 pivot = parent.getGlobalPose().transform(pivotInParent);
    PxArticulationLink* link = parent.getArticulation().createLink(&parent, PxTransform(pivot + PxVec3(0.5f * side, 0.0f, 0.0f)));
    PxRigidActorExt::createExclusiveShape(*link, PxBoxGeometry(0.5f, 0.05f, 0.05f), *gMaterial);
    PxRigidBodyExt::setMassAndUpdateInertia(*link, 1.0f);
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);   // about Z
    joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    joint->setParentPose(PxTransform(pivotInParent));
    joint->setChildPose(PxTransform(PxVec3(-0.5f * side, 0.0f, 0.0f)));
    return joint;
}

// Prints the limits of the joints, steps 150 times (1/60 s each) and prints every 15 steps the angle (unless angles is false) and the speed of
// each joint, then the highest speed of each joint.
static void step(PxScene& scene, PxArticulationJointReducedCoordinate* const* joints, const char* const* names, int count, bool angles)
{
    for (int i = 0; i < count; ++i)
        printf("  limits of %s: eTWIST %g rad/s, eSWING2 %g rad/s\n", names[i], joints[i]->getMaxJointVelocity(PxArticulationAxis::eTWIST),
            joints[i]->getMaxJointVelocity(PxArticulationAxis::eSWING2));
    printf("  step   time (s)");
    for (int i = 0; angles && i < count; ++i)
        printf("   %s angle (rad)", names[i]);
    for (int i = 0; i < count; ++i)
        printf("   %s speed (rad/s)", names[i]);
    printf("\n");
    PxReal highest[2] = { 0.0f, 0.0f };
    for (int s = 1; s <= 150; ++s)
    {
        scene.simulate(1.0f / 60.0f);
        scene.fetchResults(true);
        for (int i = 0; i < count; ++i)
            highest[i] = PxMax(highest[i], PxAbs(joints[i]->getJointVelocity(PxArticulationAxis::eSWING2)));
        if (s % 15 != 0)
            continue;
        printf("  %4d   %8.2f", s, s / 60.0f);
        for (int i = 0; angles && i < count; ++i)
            printf("   %*.4f", int(strlen(names[i])) + 12, joints[i]->getJointPosition(PxArticulationAxis::eSWING2));
        for (int i = 0; i < count; ++i)
            printf("   %*.4f", int(strlen(names[i])) + 14, joints[i]->getJointVelocity(PxArticulationAxis::eSWING2));
        printf("\n");
    }
    printf("  => highest speed in 150 steps:");
    for (int i = 0; i < count; ++i)
        printf("%s %s %.4f rad/s", i ? "," : "", names[i], highest[i]);
    printf("\n\n");
}

static void pendulum(const char* name)
{
    printf("%s\n", name);
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    if (!strcmp(name, "twist-limited"))
        joint->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    else if (!strcmp(name, "swing2-limited"))
        joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    scene->addArticulation(root->getArticulation());
    const char* names[] = { "joint" };
    step(*scene, &joint, names, 1, true);
    scene->release();
}

static void siblings()
{
    printf("siblings\n");
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joints[] = { addLink(*root, PxVec3(0.0f), 1.0f), addLink(*root, PxVec3(0.0f), -1.0f) };
    joints[1]->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    scene->addArticulation(root->getArticulation());
    const char* names[] = { "A", "B" };   // B mirrors A: its angle and speed have the opposite sign
    step(*scene, joints, names, 2, true);
    scene->release();
}

static void fastRotor()
{
    printf("fast-rotor\n");
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 1000.0f);
    joint->getChildArticulationLink().setMaxAngularVelocity(1000.0f);   // the link's own cap, 50 rad/s by default
    scene->addArticulation(root->getArticulation());
    joint->setJointVelocity(PxArticulationAxis::eSWING2, 200.0f);
    const char* names[] = { "joint" };
    step(*scene, &joint, names, 1, false);
    scene->release();
}

static void inverseDynamics()
{
    printf("inverse-dynamics\n");
    printf("  two-link chain, joint 2 bent by 1 rad; 3 rad/s on both joints in the cache before each call; results for joint 1 and joint 2\n");
    for (int limited = 0; limited < 2; ++limited)
    {
        PxScene* scene;
        PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
        PxArticulationJointReducedCoordinate* j1 = addLink(*root, PxVec3(0.0f), 1.0f);
        PxArticulationJointReducedCoordinate* j2 = addLink(j1->getChildArticulationLink(), PxVec3(0.5f, 0.0f, 0.0f), 1.0f);
        if (limited)
            j2->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
        PxArticulationReducedCoordinate& art = root->getArticulation();
        scene->addArticulation(art);
        PxArticulationCache* cache = art.createCache();
        // every joint has one dof; the dofs are in the order of the links' low-level indices, and the root (index 0) has none
        const PxU32 d1 = j1->getChildArticulationLink().getLinkIndex() - 1, d2 = j2->getChildArticulationLink().getLinkIndex() - 1;
        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointPosition[d2] = 1.0f;   // a straight chain has no Coriolis or centrifugal forces
        art.applyCache(*cache, PxArticulationCacheFlag::ePOSITION);
        art.commonInit();
        printf("  %s\n", limited ? "setMaxJointVelocity(eTWIST, 0.5) on joint 2" : "default limits");

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeCoriolisCompensation(*cache);
        printf("    computeCoriolisCompensation(): %9.4f %9.4f N m;      joint velocities in the cache afterwards: %.4f %.4f rad/s\n",
            cache->coriolisForce[d1], cache->coriolisForce[d2], cache->jointVelocity[d1], cache->jointVelocity[d2]);

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);   // joint forces 0
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeJointAcceleration(*cache);
        printf("    computeJointAcceleration():    %9.4f %9.4f rad/s^2;  joint velocities in the cache afterwards: %.4f %.4f rad/s\n",
            cache->jointAcceleration[d1], cache->jointAcceleration[d2], cache->jointVelocity[d1], cache->jointVelocity[d2]);
        cache->release();
        scene->release();
    }
    printf("\n");
}

static void immediateMode()
{
    using namespace immediate;
    printf("immediate-mode\n");
    PxArticulationDataRC data;
    data.flags = PxArticulationFlag::eFIX_BASE;
    PxArticulationCookie cookie = PxBeginCreateArticulationRC(data);
    PxArticulationLinkDataRC rootData;
    PxArticulationLinkCookie rootCookie = PxAddArticulationLink(cookie, NULL, rootData);
    PxArticulationLinkDataRC linkData;   // every axis locked
    linkData.pose = PxTransform(PxVec3(1.0f, 0.0f, 0.0f));
    PxArticulationJointDataRC& joint = linkData.inboundJoint;
    joint.type = PxArticulationJointType::eREVOLUTE;
    joint.motion[PxArticulationAxis::eSWING2] = PxArticulationMotion::eFREE;
    joint.parentPose = PxTransform(PxVec3(0.5f, 0.0f, 0.0f));
    joint.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f));
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
        joint.maxJointVelocity[i] = PxReal(i + 1);
    PxAddArticulationLink(cookie, &rootCookie, linkData);
    PxArticulationLinkHandle handles[2];
    const PxArticulationHandle articulation = PxEndCreateArticulationRC(cookie, handles, 2);
    PxArticulationJointDataRC read;
    if (articulation && PxGetJointData(handles[1], read))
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
        PxReleaseArticulation(articulation);
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    gMaterial = gPhysics->createMaterial(0.5f, 0.5f, 0.0f);
    const char* cases[] = { "control", "twist-limited", "swing2-limited", "siblings", "fast-rotor", "inverse-dynamics", "immediate-mode" };
    for (const char* name : cases)
    {
        bool wanted = argc < 2;
        for (int i = 1; i < argc; ++i)
            wanted = wanted || !strcmp(argv[i], name);
        if (!wanted)
            continue;
        if (!strcmp(name, "siblings"))
            siblings();
        else if (!strcmp(name, "fast-rotor"))
            fastRotor();
        else if (!strcmp(name, "inverse-dynamics"))
            inverseDynamics();
        else if (!strcmp(name, "immediate-mode"))
            immediateMode();
        else
            pendulum(name);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
