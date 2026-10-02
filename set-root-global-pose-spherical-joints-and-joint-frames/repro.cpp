// setRootGlobalPose() places the other links itself, in FeatherstoneArticulation::teleportRootLink(). Its documentation asks for
// updateKinematic(PxArticulationKinematicFlag::ePOSITION) afterwards, which places them again from the joint positions (teleportLinks()),
// and applyCache(eROOT_TRANSFORM) is documented to have the same outcome as the two calls together. For prismatic, revolute and fixed joints
// the two placements are the same. They differ
//   - for spherical joints: teleportRootLink() turns the link by its angular velocity times one second and does not turn it with the root;
//   - after a joint frame change (setParentPose() / setChildPose()) before the next simulation step: teleportRootLink() uses the joint
//     frames from before the change, updateKinematic() computes them again first.
// Each case builds a fixed-base articulation without gravity: the root, and a link 1 m long along x whose joint is at (0.5, 0, 0). It calls
// setRootGlobalPose() and compares the link pose relative to the root right after it with the one after the updateKinematic(ePOSITION) that
// follows (expected: the same). The links have no shapes; mass 1 kg; no damping, no joint friction.
//   revolute-moving        a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose
//   spherical-moving       a spherical joint (3 dofs) turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
//   spherical-root-turned  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
//   spherical-frames       a spherical joint at rest whose child frame is turned 90 degrees about x against its parent frame (the link is
//                          created to match); setRootGlobalPose() with the root's current pose
//   frame-changed          a revolute joint about z at rest; setParentPose() turns its parent frame 0.3 rad about z; setRootGlobalPose()
//                          with the root's current pose before the next step
//   then-step              spherical-moving and revolute-moving without the updateKinematic() call: one more simulation step, compared
//                          with the same articulation that was not teleported
// "<program> --csv 1|2 <file>" writes an animation recording instead (see record()).
#include "PxPhysicsAPI.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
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
static const PxVec3 X(1.0f, 0.0f, 0.0f), Y(0.0f, 1.0f, 0.0f), Z(0.0f, 0.0f, 1.0f);
static const PxReal kDt = 1.0f / 60.0f;

static PxScene* createScene(const PxVec3& gravity)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = gravity;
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

// childTurn: the orientation of the joint's child frame in the link (the parent frame has none); the link is created to match it
static Chain createChain(PxScene* scene, PxArticulationJointType::Enum type, const PxQuat& childTurn = PxQuat(PxIdentity))
{
    Chain c;
    c.art = gPhysics->createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setSleepThreshold(0.0f);
    c.root = c.art->createLink(NULL, PxTransform(PxIdentity));
    c.root->setMass(1.0f);
    c.root->setMassSpaceInertiaTensor(PxVec3(0.1f));
    const PxQuat linkQ = childTurn.getConjugate();   // the joint frames coincide at joint position 0
    c.link = c.art->createLink(c.root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f) + linkQ.rotate(PxVec3(0.5f, 0.0f, 0.0f)), linkQ));
    c.link->setMass(1.0f);
    c.link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    c.link->setLinearDamping(0.0f);
    c.link->setAngularDamping(0.0f);
    c.joint = c.link->getInboundJoint();
    c.joint->setJointType(type);
    const int first = type == PxArticulationJointType::eSPHERICAL ? 0 : 2;   // revolute: eSWING2 (about z); spherical: all three
    for (int axis = first; axis < 3; ++axis)
    {
        c.joint->setMotion(PxArticulationAxis::Enum(axis), PxArticulationMotion::eFREE);
        c.joint->setFrictionParams(PxArticulationAxis::Enum(axis), PxJointFrictionParams(0.0f, 0.0f, 0.0f));
    }
    c.joint->setFrictionCoefficient(0.0f);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    c.joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f), childTurn));
    scene->addArticulation(*c.art);
    return c;
}

static void step(PxScene* scene)
{
    scene->simulate(kDt);
    scene->fetchResults(true);
}

// the joint velocity about z: the revolute joint's only dof, or the spherical joint's eSWING2 dof (its third)
static void setSpeedAboutZ(const Chain& c, PxReal speed)
{
    PxArticulationCache* cache = c.art->createCache();
    c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    cache->jointVelocity[c.art->getDofs() - 1] = speed;
    c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    cache->release();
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

static void report(const char* name, const char* what, const PxTransform& before, const PxTransform& afterSet, const PxTransform& afterUpdate)
{
    const PxReal dp = (afterSet.p - afterUpdate.p).magnitude(), dq = angleBetween(afterSet.q, afterUpdate.q);
    const PxReal mp = (afterSet.p - before.p).magnitude(), mq = angleBetween(afterSet.q, before.q);
    printf("%s\n  %s\n  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): %.6f m, %.6f rad apart (expected 0)\n"
           "  the call itself moved the link relative to the root by %.6f m, %.6f rad\n\n", name, what, dp, dq, mp, mq);
}

static void caseTeleport(const char* name, PxArticulationJointType::Enum type, PxReal speed, const PxTransform* newRootPose, const PxQuat& childTurn,
    const char* what)
{
    PxScene* scene = createScene(PxVec3(0.0f));
    const Chain c = createChain(scene, type, childTurn);
    if (speed != 0.0f)
        setSpeedAboutZ(c, speed);
    step(scene);
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(newRootPose ? *newRootPose : c.root->getGlobalPose());
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    report(name, what, before, afterSet, relative(c));
    scene->release();
}

static void caseFrameChanged()
{
    PxScene* scene = createScene(PxVec3(0.0f));
    const Chain c = createChain(scene, PxArticulationJointType::eREVOLUTE);
    step(scene);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(c.root->getGlobalPose());
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    report("frame-changed", "a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose()", before, afterSet, relative(c));
    scene->release();
}

// The same articulation twice, turning at 0.5 rad/s about z: one gets setRootGlobalPose(its current pose) without updateKinematic(), then
// both take one more step.
static void caseThenStep(PxArticulationJointType::Enum type, const char* label)
{
    PxScene* scenes[2] = { createScene(PxVec3(0.0f)), createScene(PxVec3(0.0f)) };
    Chain c[2];
    for (int k = 0; k < 2; ++k)
    {
        c[k] = createChain(scenes[k], type);
        setSpeedAboutZ(c[k], 0.5f);
        step(scenes[k]);
    }
    c[0].art->setRootGlobalPose(c[0].root->getGlobalPose());
    for (int k = 0; k < 2; ++k)
        step(scenes[k]);
    const PxTransform a = relative(c[0]), b = relative(c[1]);
    printf("  %s: after one more step the teleported link is %.6f m, %.6f rad from the one that was not teleported (expected 0)\n", label,
        (a.p - b.p).magnitude(), angleBetween(a.q, b.q));
    scenes[0]->release();
    scenes[1]->release();
}

// The animation, two recordings of a spherical joint (3 dofs) without updateKinematic() after setRootGlobalPose(), each next to a reference:
//   1  under gravity, the link starting horizontal; setRootGlobalPose() with the root's current pose before steps 31 and 61. Reference: the
//      same pendulum without the calls.
//   2  no gravity, the link at rest; before steps 16, 31, 46, 61 and 76 setRootGlobalPose() turns the root 0.3 rad further about z.
//      Reference: the same, with updateKinematic(ePOSITION) after each call.
// Each row: the step, the root's angle about z, the link (centre and half axis in the xy plane), the reference link.
static void record(FILE* f, int which)
{
    const PxVec3 gravity = which == 1 ? PxVec3(0.0f, -9.81f, 0.0f) : PxVec3(0.0f);
    PxScene* scenes[2] = { createScene(gravity), createScene(gravity) };
    Chain c[2];
    for (int k = 0; k < 2; ++k)
        c[k] = createChain(scenes[k], PxArticulationJointType::eSPHERICAL);
    fprintf(f, "step,root,x,y,hx,hy,rx,ry,rhx,rhy\n");
    int turns = 0;
    for (int s = 1; s <= 90; ++s)
    {
        if (which == 1 && (s == 31 || s == 61))
            c[0].art->setRootGlobalPose(c[0].root->getGlobalPose());
        if (which == 2 && s % 15 == 1 && s > 1)
        {
            ++turns;
            for (int k = 0; k < 2; ++k)
                c[k].art->setRootGlobalPose(PxTransform(PxQuat(0.3f * PxReal(turns), Z)));
            c[1].art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
        }
        for (int k = 0; k < 2; ++k)
            step(scenes[k]);
        const PxTransform p = c[0].link->getGlobalPose(), r = c[1].link->getGlobalPose();
        const PxVec3 a = p.q.rotate(PxVec3(0.5f, 0.0f, 0.0f)), ra = r.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
        fprintf(f, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, 0.3f * PxReal(turns), p.p.x, p.p.y, a.x, a.y, r.p.x, r.p.y, ra.x, ra.y);
    }
    scenes[0]->release();
    scenes[1]->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        record(f, atoi(argv[2]));
        fclose(f);
    }
    else
    {
        const PxTransform turned(PxVec3(1.0f, 0.0f, 0.0f), PxQuat(0.6f, Y));
        caseTeleport("revolute-moving", PxArticulationJointType::eREVOLUTE, 0.5f, NULL, PxQuat(PxIdentity),
            "a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose");
        caseTeleport("spherical-moving", PxArticulationJointType::eSPHERICAL, 0.5f, NULL, PxQuat(PxIdentity),
            "a spherical joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose");
        caseTeleport("spherical-root-turned", PxArticulationJointType::eSPHERICAL, 0.0f, &turned, PxQuat(PxIdentity),
            "a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x");
        caseTeleport("spherical-frames", PxArticulationJointType::eSPHERICAL, 0.0f, NULL, PxQuat(PxHalfPi, X),
            "a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose");
        caseFrameChanged();
        printf("then-step\n");
        caseThenStep(PxArticulationJointType::eREVOLUTE, "revolute joint ");
        caseThenStep(PxArticulationJointType::eSPHERICAL, "spherical joint");
        printf("\n%d PhysX error(s)\n", gErrors.count);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
