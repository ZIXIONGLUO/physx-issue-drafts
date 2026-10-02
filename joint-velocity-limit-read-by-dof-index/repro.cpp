// setMaxJointVelocity(axis, v) stores one limit per axis, but the CPU step and three inverse dynamics queries read it by dof index, so a
// revolute joint about eSWING2 gets eTWIST's limit. Every joint below is a revolute joint about Z (eSWING2) with a 1 m link that starts
// horizontal; fixed base, gravity, no damping, no joint friction. Cases (arguments: the names of the cases to run; default: all):
//   control            a pendulum with the default limits (100 rad/s on every axis)
//   twist-limited      the same after setMaxJointVelocity(eTWIST, 0.5): eTWIST is locked, so nothing should change
//   swing2-limited     the same after setMaxJointVelocity(eSWING2, 0.5): the axis the joint turns about
//   siblings           two pendulums on the same base, setMaxJointVelocity(eTWIST, 0.5) on one of them (B) only
//   fast-rotor         no gravity; eSWING2's limit raised to 1000 rad/s, started at 200 rad/s
//   inverse-dynamics   computeCoriolisCompensation() and computeJointAcceleration() on a two-link chain, joint 2 bent by 1 rad, 3 rad/s on
//                      both joints; with the default limits, and after setMaxJointVelocity(eTWIST, 0.5) on joint 2
//   immediate-mode     a joint created with the limits 1 to 6 rad/s on its six axes, read back with PxGetJointData()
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

// Steps 150 times (1/60 s each) and returns the highest speed of each joint.
static void highestSpeeds(PxScene& scene, PxArticulationJointReducedCoordinate* const* joints, int count, PxReal* highest)
{
    for (int i = 0; i < count; ++i)
        highest[i] = 0.0f;
    for (int s = 1; s <= 150; ++s)
    {
        scene.simulate(1.0f / 60.0f);
        scene.fetchResults(true);
        for (int i = 0; i < count; ++i)
            highest[i] = PxMax(highest[i], PxAbs(joints[i]->getJointVelocity(PxArticulationAxis::eSWING2)));
    }
}

static void pendulum(const char* name)
{
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    const char* expected = "it swings freely";
    if (!strcmp(name, "twist-limited"))
    {
        joint->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
        expected = "expected as in control: eTWIST is locked";
    }
    else if (!strcmp(name, "swing2-limited"))
    {
        joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
        expected = "expected 0.50: the limit of the axis it turns about";
    }
    scene->addArticulation(root->getArticulation());
    PxReal highest;
    highestSpeeds(*scene, &joint, 1, &highest);
    printf("%-17s highest speed %.2f rad/s (%s)\n", name, highest, expected);
    scene->release();
}

static void siblings()
{
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationJointReducedCoordinate* joints[] = { addLink(*root, PxVec3(0.0f), 1.0f), addLink(*root, PxVec3(0.0f), -1.0f) };
    joints[1]->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    scene->addArticulation(root->getArticulation());
    PxReal highest[2];
    highestSpeeds(*scene, joints, 2, highest);
    printf("%-17s highest speeds A %.2f rad/s, B %.2f rad/s (expected both as in control: only B has a limit, on its locked eTWIST)\n",
        "siblings", highest[0], highest[1]);
    scene->release();
}

static void fastRotor()
{
    PxScene* scene;
    PxArticulationLink* root = createRoot(scene, PxVec3(0.0f));
    PxArticulationJointReducedCoordinate* joint = addLink(*root, PxVec3(0.0f), 1.0f);
    joint->setMaxJointVelocity(PxArticulationAxis::eSWING2, 1000.0f);
    joint->getChildArticulationLink().setMaxAngularVelocity(1000.0f);   // the link's own cap, 50 rad/s by default
    scene->addArticulation(root->getArticulation());
    joint->setJointVelocity(PxArticulationAxis::eSWING2, 200.0f);
    PxReal highest;
    highestSpeeds(*scene, &joint, 1, &highest);
    printf("%-17s highest speed %.2f rad/s (expected 200.00: it starts at 200 rad/s and nothing slows it)\n", "fast-rotor", highest);
    scene->release();
}

static void inverseDynamics()
{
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

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeCoriolisCompensation(*cache);
        const PxReal coriolis1 = cache->coriolisForce[d1], coriolis2 = cache->coriolisForce[d2];

        art.copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);   // joint forces 0
        cache->jointVelocity[d1] = cache->jointVelocity[d2] = 3.0f;
        art.computeJointAcceleration(*cache);
        printf("%-17s %-22s Coriolis force %8.4f %8.4f N m, joint accelerations %8.4f %8.4f rad/s^2%s\n", limited ? "" : "inverse-dynamics",
            limited ? "eTWIST 0.5 on joint 2:" : "default limits:", coriolis1, coriolis2, cache->jointAcceleration[d1], cache->jointAcceleration[d2],
            limited ? " (expected the same)" : "");
        cache->release();
        scene->release();
    }
}

static void immediateMode()
{
    using namespace immediate;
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
        printf("%-17s limits given", "immediate-mode");
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
            printf(" %g", joint.maxJointVelocity[i]);
        printf(" rad/s, read back");
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
            printf(" %g", read.maxJointVelocity[i]);
        printf(" rad/s (expected the same; eTWIST to eZ)\n");
    }
    else
        printf("%-17s the articulation was not created\n", "immediate-mode");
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
