// A mimic joint or a fixed tendon joint on an axis without a degree of freedom.
// A locked axis has no dof. Its entry in the joint's invDofIds table is still 0xff if the axis was never unlocked, or the dof index it had
// when the articulation was last added to a scene (configureJointDofs() writes only the axes that are not locked). The solver uses the entry
// as a dof index without a check.
// The cases (arguments: the names of the cases to run; default: all):
//   control                no mimic joint and no tendon
//   mimic-locked           createMimicJoint() on a locked axis
//   tendon-control         a fixed tendon with a tendon joint on joint 2's eTWIST, which is not locked
//   tendon-locked          the same tendon with the tendon joint on a locked axis
//   tendon-axis-changed    the tendon of tendon-control; while the articulation is in the scene, setCoefficient() moves the tendon joint to a
//                          locked axis
//   tendon-axis-moved      joint 2 spherical with eTWIST and eSWING1 unlocked; in the scene, setCoefficient() moves the tendon joint from eTWIST
//                          to eSWING1, then the articulation is removed from the scene and added back
//   mimic-locked-later     a mimic joint on two unlocked axes; the articulation leaves the scene, setMotion() locks one of them, it comes back
//   unlocked-later         a tendon joint created on joint 2's locked eSWING1; then joint 2 becomes spherical with eSWING1 unlocked, and the
//                          articulation is added
//   aggregate              the articulation of mimic-locked in an aggregate with a rigid box, added with addAggregate(); and added to an
//                          aggregate that is already in the scene
// The articulation: fixed base, no gravity, no damping, no joint friction; two revolute joints about x (eTWIST unlocked, every other axis locked),
// every dof started at 1 rad/s. 60 steps of 0.02 s; two joint axes are printed every 10 steps. The tendons have a stiffness of 10.
#include "PxPhysicsAPI.h"
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct PrintingErrorCallback : PxErrorCallback
{
    int count = 0;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static PrintingErrorCallback gErrors;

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
        j->setJointType(PxArticulationJointType::eREVOLUTE);   // about x
        j->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
        j->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
        j->setParentPose(PxTransform(PxVec3(0.0f, -0.25f, 0.0f)));
        j->setChildPose(PxTransform(PxVec3(0.0f, 0.25f, 0.0f)));
    }
    return link;
}

struct Chain
{
    PxArticulationReducedCoordinate* art;
    PxArticulationLink* l1;
    PxArticulationLink* l2;
    PxArticulationJointReducedCoordinate* j1;
    PxArticulationJointReducedCoordinate* j2;
};

// the root and two links hanging from it, joints 1 and 2 revolute about x
static Chain createChain(PxPhysics& physics, PxMaterial& mat)
{
    Chain c;
    c.art = physics.createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    c.art->setSleepThreshold(0.0f);   // never asleep: in some cases the joints do not move
    PxArticulationLink* root = addLink(c.art, NULL, PxVec3(0.0f, 3.0f, 0.0f), mat);
    c.l1 = addLink(c.art, root, PxVec3(0.0f, 2.5f, 0.0f), mat);
    c.l2 = addLink(c.art, c.l1, PxVec3(0.0f, 2.0f, 0.0f), mat);
    c.j1 = c.l1->getInboundJoint();
    c.j2 = c.l2->getInboundJoint();
    return c;
}

// the position or speed of a joint axis, or "locked"
static void printAxis(PxArticulationJointReducedCoordinate* joint, PxArticulationAxis::Enum axis, bool speed, int width)
{
    if (joint->getMotion(axis) == PxArticulationMotion::eLOCKED)
        printf("   %*s", width, "locked");
    else
        printf("   %*.4f", width, speed ? joint->getJointVelocity(axis) : joint->getJointPosition(axis));
}

static const char* axisName(PxArticulationAxis::Enum axis)
{
    return axis == PxArticulationAxis::eTWIST ? "eTWIST" : axis == PxArticulationAxis::eSWING1 ? "eSWING1" : "another axis";
}

// a fixed tendon rooted at link 1 with a tendon joint on link 2's axis
static PxArticulationTendonJoint* addTendon(const Chain& c, PxArticulationAxis::Enum axis)
{
    PxArticulationFixedTendon* tendon = c.art->createFixedTendon();
    tendon->setStiffness(10.0f);
    PxArticulationTendonJoint* rootJoint = tendon->createTendonJoint(NULL, PxArticulationAxis::eTWIST, 1.0f, 1.0f, c.l1);   // the root's axis is not used
    return tendon->createTendonJoint(rootJoint, axis, 1.0f, 1.0f, c.l2);
}

static PxScene* createScene(PxPhysics& physics, PxDefaultCpuDispatcher* dispatcher)
{
    PxSceneDesc desc(physics.getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    return physics.createScene(desc);
}

static void run(PxPhysics& physics, const char* name)
{
    printf("%s\n", name);
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxScene* scene = createScene(physics, dispatcher);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);
    const Chain c = createChain(physics, *mat);
    // the two joint axes printed
    PxArticulationJointReducedCoordinate* shown[2] = { c.j1, c.j2 };
    PxArticulationAxis::Enum shownAxis[2] = { PxArticulationAxis::eTWIST, PxArticulationAxis::eTWIST };
    const char* shownName[2] = { "joint 1", "joint 2" };

    const int errorsBefore = gErrors.count;
    char setup[200] = "no mimic joint or tendon";
    PxArticulationTendonJoint* tendonJoint = NULL;
    if (!strcmp(name, "mimic-locked"))
        snprintf(setup, sizeof(setup), "createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned %s",
            c.art->createMimicJoint(*c.j1, PxArticulationAxis::eSWING1, *c.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f) ? "a mimic joint" : "NULL");
    else if (!strcmp(name, "unlocked-later"))
    {
        tendonJoint = addTendon(c, PxArticulationAxis::eSWING1);
        c.j2->setJointType(PxArticulationJointType::eSPHERICAL);
        c.j2->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
        snprintf(setup, sizeof(setup), "createTendonJoint(on l2, eSWING1 (locked)) returned %s; then j2 spherical, eSWING1 unlocked",
            tendonJoint ? "a tendon joint" : "NULL");
        shown[0] = c.j2;
        shownAxis[1] = PxArticulationAxis::eSWING1;
        shownName[0] = "j2 eTWIST";
        shownName[1] = "j2 eSWING1";
    }
    else if (!strncmp(name, "tendon-", 7))
    {
        if (!strcmp(name, "tendon-axis-moved"))
        {
            c.j2->setJointType(PxArticulationJointType::eSPHERICAL);
            c.j2->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
            shown[0] = c.j2;
            shownAxis[1] = PxArticulationAxis::eSWING1;
            shownName[0] = "j2 eTWIST";
            shownName[1] = "j2 eSWING1";
        }
        const PxArticulationAxis::Enum axis = !strcmp(name, "tendon-locked") ? PxArticulationAxis::eSWING1 : PxArticulationAxis::eTWIST;
        tendonJoint = addTendon(c, axis);
        snprintf(setup, sizeof(setup), "createTendonJoint(on l2, %s%s) returned %s", axisName(axis), axis == PxArticulationAxis::eSWING1 ? " (locked)" : "",
            tendonJoint ? "a tendon joint" : "NULL");
    }
    else if (!strcmp(name, "mimic-locked-later"))
        c.art->createMimicJoint(*c.j1, PxArticulationAxis::eTWIST, *c.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);   // both axes unlocked
    bool added = scene->addArticulation(*c.art);
    if (added && (!strcmp(name, "tendon-axis-changed") || !strcmp(name, "tendon-axis-moved")))
    {
        tendonJoint->setCoefficient(PxArticulationAxis::eSWING1, 1.0f, 1.0f);   // locked in j2 for tendon-axis-changed, unlocked for tendon-axis-moved
        PxArticulationAxis::Enum axis;
        PxReal coefficient, recipCoefficient;
        tendonJoint->getCoefficient(axis, coefficient, recipCoefficient);
        const bool moved = !strcmp(name, "tendon-axis-moved");
        if (moved)
        {
            scene->removeArticulation(*c.art);
            added = scene->addArticulation(*c.art);
        }
        snprintf(setup, sizeof(setup), "in the scene, setCoefficient(eSWING1%s); getCoefficient() reports %s%s", moved ? "" : " (locked)", axisName(axis),
            moved ? "; removed from the scene and added back" : "");
    }
    else if (added && !strcmp(name, "mimic-locked-later"))
    {
        scene->removeArticulation(*c.art);
        c.j1->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eLOCKED);   // the axis the mimic joint couples
        snprintf(setup, sizeof(setup), "setMotion(j1 eTWIST, eLOCKED) was %s; added back to the scene",
            c.j1->getMotion(PxArticulationAxis::eTWIST) == PxArticulationMotion::eLOCKED ? "applied" : "not applied");
        added = scene->addArticulation(*c.art);
    }
    printf("  setup: %s; %d PhysX error(s)\n", setup, gErrors.count - errorsBefore);

    PxArticulationCache* cache = added ? c.art->createCache() : NULL;
    if (!cache)
        printf("  => not simulated: addArticulation() returned false\n");
    else
    {
        c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
        for (PxU32 i = 0; i < c.art->getDofs(); ++i)
            cache->jointVelocity[i] = 1.0f;
        c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);

        printf("  step   %10s (rad)   %10s (rad)   %10s (rad/s)   %10s (rad/s)\n", shownName[0], shownName[1], shownName[0], shownName[1]);
        bool allFinite = true;
        for (int step = 1; step <= 60; ++step)
        {
            scene->simulate(0.02f);
            scene->fetchResults(true);
            c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
            for (PxU32 i = 0; i < c.art->getDofs(); ++i)
                allFinite = allFinite && PxIsFinite(cache->jointPosition[i]) && PxIsFinite(cache->jointVelocity[i]);
            if (step % 10 == 0)
            {
                printf("  %4d", step);
                for (int k = 0; k < 4; ++k)
                    printAxis(shown[k % 2], shownAxis[k % 2], k >= 2, k >= 2 ? 18 : 16);
                printf("\n");
            }
        }
        printf("  => %s after 60 steps\n", allFinite ? "all finite" : "NOT finite");
        cache->release();
    }
    printf("\n");
    scene->release();
    dispatcher->release();
}

static void runAggregate(PxPhysics& physics)
{
    printf("aggregate\n");
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxScene* scene = createScene(physics, dispatcher);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);
    const PxAggregateFilterHint hint = PxGetAggregateFilterHint(PxAggregateType::eGENERIC, false);

    // an aggregate with a rigid box and the articulation of mimic-locked, then added to the scene
    const Chain a = createChain(physics, *mat);
    a.art->createMimicJoint(*a.j1, PxArticulationAxis::eSWING1, *a.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);
    PxAggregate* first = physics.createAggregate(8, 8, hint);
    first->addActor(*PxCreateDynamic(physics, PxTransform(PxVec3(2.0f, 0.0f, 0.0f)), PxBoxGeometry(0.1f, 0.1f, 0.1f), *mat, 1.0f));
    first->addArticulation(*a.art);
    const bool firstAdded = scene->addAggregate(*first);
    printf("  addAggregate() with a box and that articulation returned %s; the scene has %u rigid dynamic actor(s)\n", firstAdded ? "true" : "false",
        scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC));

    // an empty aggregate in the scene, then the same kind of articulation added to it
    const Chain b = createChain(physics, *mat);
    b.art->createMimicJoint(*b.j1, PxArticulationAxis::eSWING1, *b.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);
    PxAggregate* second = physics.createAggregate(8, 8, hint);
    scene->addAggregate(*second);
    const bool secondAdded = second->addArticulation(*b.art);
    printf("  PxAggregate::addArticulation() on an aggregate in the scene returned %s; the aggregate has %u actor(s)\n", secondAdded ? "true" : "false",
        second->getNbActors());
    printf("  => addAggregate() %s, PxAggregate::addArticulation() %s\n\n", firstAdded ? "accepted" : "refused", secondAdded ? "accepted" : "refused");
    scene->release();
    dispatcher->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    const char* cases[] = { "control", "mimic-locked", "tendon-control", "tendon-locked", "tendon-axis-changed", "tendon-axis-moved", "mimic-locked-later",
        "unlocked-later", "aggregate" };
    for (const char* name : cases)
    {
        bool wanted = argc < 2;
        for (int i = 1; i < argc; ++i)
            wanted = wanted || !strcmp(argv[i], name);
        if (!wanted)
            continue;
        if (!strcmp(name, "aggregate"))
            runAggregate(*physics);
        else
            run(*physics, name);
    }
    physics->release();
    foundation->release();
    return 0;
}
