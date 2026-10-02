// setRootGlobalPose() places the other links itself, in FeatherstoneArticulation::teleportRootLink(), while updateKinematic(ePOSITION)
// places them from the joint positions (teleportLinks()). The two should agree. Each case calls setRootGlobalPose(), then
// updateKinematic(ePOSITION), and prints how each call moved the link relative to the root. Fixed base, no gravity, no damping; the root,
// and a link 1 m long along x whose joint is at (0.5, 0, 0). Cases:
//   revolute-moving            a revolute joint about z turning at 0.5 rad/s; the root's current pose
//   spherical-moving           a spherical joint (3 dofs) turning at 0.5 rad/s about z; the root's current pose
//   spherical-root-turned      a spherical joint at rest; the root turned 0.6 rad about y and moved 1 m along x
//   spherical-frames           a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; the root's
//                              current pose
//   frame-changed              a revolute joint about z at rest, its parent frame turned 0.3 rad about z by setParentPose() just before; the
//                              root's current pose
//   spherical-collected-turn   a spherical joint with eTWIST (x) locked, turned 90 degrees about x through its two swings, at rest; the
//                              root's current pose
// Then spherical-moving and frame-changed again without updateKinematic(): one more step, compared with the same chain without the call.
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

// "0.2474 m  0.5000 rad": how far the link is from where it was
static const char* distance(char* text, const PxTransform& a, const PxTransform& b)
{
    snprintf(text, 32, "%.4f m  %.4f rad", (b.p - a.p).magnitude(), angleBetween(a.q, b.q));
    return text;
}

// setRootGlobalPose(), then updateKinematic(ePOSITION): one row of the table, with how far setRootGlobalPose() should move the link
static void teleport(const char* name, const Chain& c, const PxTransform& rootPose, PxReal expectedM, PxReal expectedRad)
{
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(rootPose);
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    const PxTransform afterUpdate = relative(c);
    char set[32], expected[32], update[32];
    snprintf(expected, 32, "%.4f m  %.4f rad", expectedM, expectedRad);
    printf("%-26s %-37s%-23s%s\n", name, distance(set, before, afterSet), expected, distance(update, afterSet, afterUpdate));
}

static void caseMoving(const char* name, PxArticulationJointType::Enum type)
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, type);
    c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    step(scene);
    teleport(name, c, c.root->getGlobalPose(), 0.0f, 0.0f);
    scene->release();
}

static void caseRootTurned()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL);
    step(scene);
    teleport("spherical-root-turned", c, PxTransform(PxVec3(1.0f, 0.0f, 0.0f), PxQuat(0.6f, Y)), 0.0f, 0.0f);   // it turns with the root
    scene->release();
}

static void caseFrames()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxHalfPi, X));
    step(scene);
    teleport("spherical-frames", c, c.root->getGlobalPose(), 0.0f, 0.0f);
    scene->release();
}

static void caseFrameChanged()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eREVOLUTE);
    step(scene);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    teleport("frame-changed", c, c.root->getGlobalPose(), 2.0f * 0.5f * PxSin(0.15f), 0.3f);   // placed with the new frame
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

// the turn about the locked axis is dropped, as updateKinematic() drops it
static void caseCollectedTurn()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxIdentity), true);
    collectTurnAboutX(scene, c);
    const PxQuat q = relative(c).q;
    const PxReal aboutX = 2.0f * PxAtan2(PxAbs(q.x), PxAbs(q.w));
    const PxReal positions = PxMax(PxAbs(c.joint->getJointPosition(PxArticulationAxis::eSWING1)), PxAbs(c.joint->getJointPosition(PxArticulationAxis::eSWING2)));
    teleport("spherical-collected-turn", c, c.root->getGlobalPose(), 0.0f, aboutX);
    printf("(before the call that link was turned %.4f rad about x, its locked axis, while its joint positions were at most %.4f rad)\n", aboutX, positions);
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
    char text[32];
    printf("%-26s %s\n", frameChanged ? "frame-changed" : "spherical-moving", distance(text, relative(c[1]), relative(c[0])));
    scenes[0]->release();
    scenes[1]->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    printf("%-26s %-37s%-23s%s\n", "", "setRootGlobalPose() moved the link", "expected", "updateKinematic() then moved it");
    caseMoving("revolute-moving", PxArticulationJointType::eREVOLUTE);
    caseMoving("spherical-moving", PxArticulationJointType::eSPHERICAL);
    caseRootTurned();
    caseFrames();
    caseFrameChanged();
    caseCollectedTurn();
    printf("\nWithout updateKinematic(), after one more step: how far the link is from the same chain without the call (expected 0)\n");
    caseThenStep(false);
    caseThenStep(true);
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
