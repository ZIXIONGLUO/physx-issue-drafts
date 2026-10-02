// setRootGlobalPose() places the other links itself, in FeatherstoneArticulation::teleportRootLink(); updateKinematic(ePOSITION) places them
// from the joint positions (teleportLinks()), and applyCache(eROOT_TRANSFORM) is documented to give the same result as the two calls together.
// For prismatic, revolute and fixed joints the two placements are the same. For spherical joints teleportRootLink() turns the link by its
// angular velocity times one second, does not turn it with the root, and mixes up the joint frames' orientations; and after a joint frame
// change it uses the frames from before the change. Each case builds a fixed-base articulation without gravity, no damping, no joint
// friction: the root, and a link 1 m long along x whose joint is at (0.5, 0, 0). It calls setRootGlobalPose(), then updateKinematic(ePOSITION),
// and prints how each call moved the link relative to the root.
//   revolute-moving             a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose
//   spherical-moving            a spherical joint (3 dofs) turning at 0.5 rad/s about z; the same call
//   spherical-root-turned       a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
//   spherical-frames            a spherical joint at rest whose child frame is turned 90 degrees about x against its parent frame (the link
//                               is created to match); setRootGlobalPose() with the root's current pose
//   frame-changed               a revolute joint about z at rest; setParentPose() turns its parent frame 0.3 rad about z; setRootGlobalPose()
//                               with the root's current pose before the next step
//   spherical-collected-turn    a spherical joint with eTWIST (about x) locked, turned +90 degrees about y, +90 about z and -90 about y,
//                               one second each: the link ends turned 90 degrees about x, the locked axis; then at rest, the same call
//   then-step                   spherical-moving and frame-changed without updateKinematic(): one more step, compared with the same
//                               articulation without the setRootGlobalPose() call
#include "PxPhysicsAPI.h"
#include <cstdio>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;
static const PxVec3 X(1.0f, 0.0f, 0.0f), Y(0.0f, 1.0f, 0.0f), Z(0.0f, 0.0f, 1.0f);

static PxScene* createScene()
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    return gPhysics->createScene(desc);
}

struct Chain
{
    PxArticulationReducedCoordinate* art;
    PxArticulationLink* root;
    PxArticulationLink* link;
    PxArticulationJointReducedCoordinate* joint;
};

// childTurn: the orientation of the joint's child frame in the link (the parent frame has none); the link is created to match it.
// A revolute joint turns about z (eSWING2); a spherical joint has eSWING1 and eSWING2 unlocked, and eTWIST unless lockTwist.
static Chain createChain(PxScene* scene, PxArticulationJointType::Enum type, const PxQuat& childTurn = PxQuat(PxIdentity), bool lockTwist = false)
{
    Chain c;
    c.art = gPhysics->createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setSleepThreshold(0.0f);   // never asleep: several cases start at rest
    c.root = c.art->createLink(NULL, PxTransform(PxIdentity));
    const PxQuat linkQ = childTurn.getConjugate();   // the joint frames coincide at joint position 0
    c.link = c.art->createLink(c.root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f) + linkQ.rotate(PxVec3(0.5f, 0.0f, 0.0f)), linkQ));
    c.link->setMass(1.0f);
    c.link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    c.link->setLinearDamping(0.0f);
    c.link->setAngularDamping(0.0f);
    c.joint = c.link->getInboundJoint();
    c.joint->setJointType(type);
    const int first = type == PxArticulationJointType::eSPHERICAL ? (lockTwist ? 1 : 0) : 2;
    for (int axis = first; axis < 3; ++axis)
        c.joint->setMotion(PxArticulationAxis::Enum(axis), PxArticulationMotion::eFREE);
    c.joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    c.joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f), childTurn));
    scene->addArticulation(*c.art);
    return c;
}

static void step(PxScene* scene, int steps = 1)
{
    for (int s = 0; s < steps; ++s)
    {
        scene->simulate(1.0f / 60.0f);
        scene->fetchResults(true);
    }
}

static PxTransform relative(const Chain& c)
{
    return c.root->getGlobalPose().getInverse() * c.link->getGlobalPose();
}

static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat d = a.getConjugate() * b;
    return 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w));
}

// setRootGlobalPose(), then updateKinematic(ePOSITION); prints how each moved the link relative to the root
static void teleport(const Chain& c, const PxTransform& rootPose, const char* expected)
{
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(rootPose);
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    const PxTransform afterUpdate = relative(c);
    printf("  setRootGlobalPose() moved the link relative to the root by %.4f m, %.4f rad (expected %s)\n", (afterSet.p - before.p).magnitude(),
        angleBetween(before.q, afterSet.q), expected);
    printf("  updateKinematic(ePOSITION) then moved it by %.6f m, %.6f rad (expected 0: the first call already placed it the same way)\n\n",
        (afterUpdate.p - afterSet.p).magnitude(), angleBetween(afterSet.q, afterUpdate.q));
}

static void caseMoving(const char* name, PxArticulationJointType::Enum type)
{
    printf("%s\n  a %s joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose\n", name,
        type == PxArticulationJointType::eSPHERICAL ? "spherical" : "revolute");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, type);
    c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    step(scene);
    teleport(c, c.root->getGlobalPose(), "0 m, 0 rad");
    scene->release();
}

static void caseRootTurned()
{
    printf("spherical-root-turned\n  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL);
    step(scene);
    teleport(c, PxTransform(PxVec3(1.0f, 0.0f, 0.0f), PxQuat(0.6f, Y)), "0 m, 0 rad: it turns with the root");
    scene->release();
}

static void caseFrames()
{
    printf("spherical-frames\n  a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxHalfPi, X));
    step(scene);
    teleport(c, c.root->getGlobalPose(), "0 m, 0 rad");
    scene->release();
}

static void caseFrameChanged()
{
    printf("frame-changed\n  a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose() with the root's current pose\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eREVOLUTE);
    step(scene);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    teleport(c, c.root->getGlobalPose(), "0.1494 m, 0.3000 rad: placed with the new frame");
    scene->release();
}

// +90 degrees about the link's y axis, +90 about its z axis, -90 about its y axis, one second each, then at rest
static void collectTurnAboutX(PxScene* scene, const Chain& c)
{
    const PxArticulationAxis::Enum axes[3] = { PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2, PxArticulationAxis::eSWING1 };
    const PxReal speeds[3] = { PxHalfPi, PxHalfPi, -PxHalfPi };
    for (int phase = 0; phase < 3; ++phase)
    {
        c.joint->setJointVelocity(PxArticulationAxis::eSWING1, 0.0f);
        c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.0f);
        c.joint->setJointVelocity(axes[phase], speeds[phase]);
        step(scene, 60);
    }
    c.joint->setJointVelocity(PxArticulationAxis::eSWING1, 0.0f);
    c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.0f);
    step(scene);
}

static void caseCollectedTurn()
{
    printf("spherical-collected-turn\n  a spherical joint with eTWIST (about x) locked, turned to 90 degrees about x through its two swings, at rest; setRootGlobalPose() with the root's current pose\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxIdentity), true);
    collectTurnAboutX(scene, c);
    const PxQuat q = relative(c).q;
    printf("  setup: the link is turned %.4f rad from its rest orientation, %.4f rad of it about x; the joint positions read %.4f and %.4f rad\n",
        angleBetween(PxQuat(PxIdentity), q), 2.0f * PxAtan2(PxAbs(q.x), PxAbs(q.w)), c.joint->getJointPosition(PxArticulationAxis::eSWING1),
        c.joint->getJointPosition(PxArticulationAxis::eSWING2));
    teleport(c, c.root->getGlobalPose(), "the turn about the locked axis is dropped, as updateKinematic() drops it");
    scene->release();
}

// The same articulation twice; one gets setRootGlobalPose(its current pose) without updateKinematic(), then both take one more step.
static void caseThenStep(bool frameChanged)
{
    PxScene* scenes[2] = { createScene(), createScene() };
    Chain c[2];
    for (int k = 0; k < 2; ++k)
    {
        c[k] = createChain(scenes[k], frameChanged ? PxArticulationJointType::eREVOLUTE : PxArticulationJointType::eSPHERICAL);
        if (!frameChanged)
            c[k].joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
        step(scenes[k]);
        if (frameChanged)
            c[k].joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    }
    c[0].art->setRootGlobalPose(c[0].root->getGlobalPose());
    for (int k = 0; k < 2; ++k)
        step(scenes[k]);
    const PxTransform a = relative(c[0]), b = relative(c[1]);
    printf("  %s: after one more step the link is %.6f m, %.6f rad from the one without the call (expected 0)\n",
        frameChanged ? "frame-changed   " : "spherical-moving", (a.p - b.p).magnitude(), angleBetween(a.q, b.q));
    scenes[0]->release();
    scenes[1]->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    caseMoving("revolute-moving", PxArticulationJointType::eREVOLUTE);
    caseMoving("spherical-moving", PxArticulationJointType::eSPHERICAL);
    caseRootTurned();
    caseFrames();
    caseFrameChanged();
    caseCollectedTurn();
    printf("then-step\n");
    caseThenStep(false);
    caseThenStep(true);
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
