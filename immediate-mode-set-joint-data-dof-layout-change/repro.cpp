// Reproduction and regression test: PhysX 5.9.0 immediate-mode articulations (commit 517a0073).
//
// PxSetJointData() records a joint change, and the next PxComputeUnconstrainedVelocities() / PxComputeUnconstrainedVelocitiesTGS()
// applies it in FeatherstoneArticulation::jcalc<true>(). When the change alters the free axes of a joint, and with them the dof layout
// of the articulation, jcalc<true>() lays the dofs out again without carrying any per-dof value across and without recomputing the
// motion matrices; and on every joint change it rewrites all drive targets from the joint cores. The cases:
//   C   drive targets set in the same PxSetJointData() call as a dof growth (revolute -> spherical, 1 -> 3 dofs) are lost;
//   D   after that growth the chain does not move under gravity like a chain built spherical from the start (PGS);
//   D2  the same through the TGS entry points;
//   E   position, velocity, force and drive target of the joint behind a dof growth are zeroed;
//   E2  the same for a dof shrink (spherical -> revolute, 3 -> 1 dofs);
//   F1  a revolute joint moved from twist to swing2 (same dof count) starts swing2 at the old twist position;
//   F2  after that axis change the joint does not move like a joint built on swing2;
//   G   a drive target written through PxApplyArticulationCache() is reverted by a later PxSetJointData() change of another joint,
//       and a target changed through PxSetJointData() does not read back until the next unconstrained-velocity computation;
//   H   every change of the dof total leaks the replaced joint arrays (ArticulationData::resizeJointData() does not free them).
// Every case compares against an articulation built with the final structure from the start, or against values it wrote itself,
// and first reads back its own setup: a case whose setup did not take prints SETUP-INVALID instead of PASS or FAIL.
// Arguments: the names of the cases to run (default: all). Exit code: the number of failed cases.
// "<program> --csv D <file>" / "--csv E <file>" writes the link poses at every step instead, for the animation (see recordD / recordE).
// Build: link the PhysX 5.9.0 static libraries (PhysX, PhysXCommon, PhysXFoundation, PhysXExtensions, PhysXPvdSDK, PhysXCooking,
// PhysXCharacterKinematic, *_static_64), define PX_PHYSX_STATIC_LIB, static CRT (/MT).
#include "PxPhysicsAPI.h"
#include "PxImmediateMode.h"
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace physx;
using immediate::PxArticulationCookie;
using immediate::PxArticulationDataRC;
using immediate::PxArticulationHandle;
using immediate::PxArticulationJointDataRC;
using immediate::PxArticulationLinkCookie;
using immediate::PxArticulationLinkDataRC;
using immediate::PxArticulationLinkDerivedDataRC;
using immediate::PxArticulationLinkHandle;
using immediate::PxSpatialVector;

// the default allocator, counting the allocations that are alive (case H)
class CountingAllocator : public PxAllocatorCallback
{
public:
    CountingAllocator() : mLive(0) {}
    virtual void* allocate(size_t size, const char* typeName, const char* filename, int line) override
    {
        ++mLive;
        return mDefault.allocate(size, typeName, filename, line);
    }
    virtual void deallocate(void* ptr) override
    {
        if (ptr)
            --mLive;
        mDefault.deallocate(ptr);
    }
    long long live() const { return mLive; }
private:
    PxDefaultAllocator mDefault;
    long long mLive;
};

static CountingAllocator gAllocator;
static PxDefaultErrorCallback gErrorCallback;

static const PxArticulationMotion::Enum FREE = PxArticulationMotion::eFREE;
static const PxArticulationMotion::Enum LOCKED = PxArticulationMotion::eLOCKED;
static const PxVec3 NO_GRAVITY(0.0f);
static const PxVec3 GRAVITY(0.0f, -9.81f, 0.0f);

static const char* verdict(bool pass, bool setup)
{
    return pass ? "PASS" : (setup ? "FAIL" : "SETUP-INVALID");
}

struct Joint
{
    PxArticulationJointType::Enum type;
    PxArticulationMotion::Enum motion[PxArticulationAxis::eCOUNT];
};

// a joint type with its three angular motions, linear axes locked
static Joint joint(PxArticulationJointType::Enum type, PxArticulationMotion::Enum twist, PxArticulationMotion::Enum swing1, PxArticulationMotion::Enum swing2)
{
    const PxArticulationMotion::Enum motions[PxArticulationAxis::eCOUNT] = { twist, swing1, swing2, LOCKED, LOCKED, LOCKED };
    Joint j;
    j.type = type;
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
        j.motion[i] = motions[i];
    return j;
}

// a fixed-base chain along +x: the root at the origin, link k (k = 1..nbJoints) centred at (k, 0, 0) m behind joint k at (k - 0.5, 0, 0) m;
// unit mass and inertia, default damping, every drive target 0
static PxArticulationHandle createChain(const Joint* joints, PxU32 nbJoints, PxArticulationLinkHandle* handles)
{
    PxArticulationDataRC data;
    data.flags = PxArticulationFlag::eFIX_BASE;
    PxArticulationCookie cookie = immediate::PxBeginCreateArticulationRC(data);
    PxArticulationLinkDataRC rootData;
    PxArticulationLinkCookie parent = immediate::PxAddArticulationLink(cookie, NULL, rootData);
    for (PxU32 k = 0; k < nbJoints; ++k)
    {
        PxArticulationLinkDataRC linkData;
        linkData.pose = PxTransform(PxVec3(PxReal(k + 1), 0.0f, 0.0f));
        PxArticulationJointDataRC& j = linkData.inboundJoint;
        j.type = joints[k].type;
        j.parentPose = PxTransform(PxVec3(0.5f, 0.0f, 0.0f));
        j.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f));
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
        {
            j.motion[i] = joints[k].motion[i];
            j.targetPos[i] = 0.0f;
            j.targetVel[i] = 0.0f;
        }
        const PxArticulationLinkCookie link = immediate::PxAddArticulationLink(cookie, &parent, linkData);
        parent = link;
    }
    return immediate::PxEndCreateArticulationRC(cookie, handles, nbJoints + 1);
}

// one step as SnippetImmediateArticulation runs one, without contacts: unconstrained velocities, internal constraints, body update
static void step(PxArticulationHandle articulation, bool tgs, const PxVec3& gravity)
{
    const PxReal dt = 1.0f / 60.0f;
    const PxU32 positionIterations = 4;
    PxArticulationHandle articulations[1] = { articulation };
    alignas(16) PxSpatialVector deltaV[16];   // the solver's per-link scratch
    if (tgs)
    {
        const PxReal stepDt = dt / PxReal(positionIterations);
        immediate::PxComputeUnconstrainedVelocitiesTGS(articulation, gravity, stepDt, dt, 1.0f / stepDt, 1.0f / dt, 1.0f);
        immediate::PxSolveConstraintsTGS(NULL, 0, NULL, NULL, NULL, 0, positionIterations, 1, stepDt, 1.0f / stepDt, 1, articulations, NULL, deltaV);
        immediate::PxUpdateArticulationBodiesTGS(articulation, dt);
    }
    else
    {
        immediate::PxComputeUnconstrainedVelocities(articulation, gravity, dt, 1.0f);
        immediate::PxSolveConstraints(NULL, 0, NULL, NULL, NULL, NULL, 0, positionIterations, 1, dt, 1.0f / dt, 1, articulations, NULL, deltaV);
        immediate::PxUpdateArticulationBodies(articulation, dt);
    }
}

static PxReal* cacheArray(PxArticulationCache& cache, PxArticulationCacheFlag::Enum what)
{
    switch (what)
    {
    case PxArticulationCacheFlag::ePOSITION: return cache.jointPosition;
    case PxArticulationCacheFlag::eVELOCITY: return cache.jointVelocity;
    case PxArticulationCacheFlag::eFORCE: return cache.jointForce;
    case PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS: return cache.jointTargetPositions;
    default: return NULL;
    }
}

// one dof's value, read through a cache sized for the current dof count
static PxReal readDof(PxArticulationHandle articulation, PxArticulationCacheFlag::Enum what, PxU32 dof)
{
    PxArticulationCache* cache = immediate::PxCreateArticulationCache(articulation);
    immediate::PxCopyInternalStateToArticulationCache(articulation, *cache, what);
    const PxReal value = cacheArray(*cache, what)[dof];
    immediate::PxReleaseArticulationCache(*cache);
    return value;
}

// one dof's value, written through the cache; the other dofs keep theirs
static void writeDof(PxArticulationHandle articulation, PxArticulationCacheFlag::Enum what, PxU32 dof, PxReal value)
{
    PxArticulationCache* cache = immediate::PxCreateArticulationCache(articulation);
    immediate::PxCopyInternalStateToArticulationCache(articulation, *cache, what);
    cacheArray(*cache, what)[dof] = value;
    immediate::PxApplyArticulationCache(articulation, *cache, what);
    immediate::PxReleaseArticulationCache(*cache);
}

static PxVec3 linkPosition(const PxArticulationLinkHandle& link)
{
    PxArticulationLinkDerivedDataRC data;
    immediate::PxGetLinkData(link, data);
    return data.pose.p;
}

// the joint type and motions through PxSetJointData(), everything else as the joint has it
static bool setJoint(const PxArticulationLinkHandle& link, const Joint& j)
{
    PxArticulationJointDataRC data;
    if (!immediate::PxGetJointData(link, data))
        return false;
    data.type = j.type;
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
        data.motion[i] = j.motion[i];
    return immediate::PxSetJointData(link, data);
}

// ---- cases ----------------------------------------------------------------------------------------------------------------------------

static bool caseTargetsAfterGrowth()   // C
{
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createChain(&revolute, 1, h);
    if (!x)
    {
        printf("[SETUP-INVALID] C: articulation creation failed\n");
        return false;
    }
    PxArticulationJointDataRC data;
    bool set = immediate::PxGetJointData(h[1], data);
    data.targetPos[PxArticulationAxis::eTWIST] = 0.1f;
    set = set && immediate::PxSetJointData(h[1], data);
    step(x, false, NO_GRAVITY);
    const PxReal before = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);

    set = set && immediate::PxGetJointData(h[1], data);
    data.type = PxArticulationJointType::eSPHERICAL;
    data.motion[PxArticulationAxis::eTWIST] = FREE;
    data.motion[PxArticulationAxis::eSWING1] = FREE;
    data.motion[PxArticulationAxis::eSWING2] = FREE;
    data.targetPos[PxArticulationAxis::eTWIST] = 0.11f;
    data.targetPos[PxArticulationAxis::eSWING1] = 0.22f;
    data.targetPos[PxArticulationAxis::eSWING2] = 0.33f;
    set = set && immediate::PxSetJointData(h[1], data);
    step(x, false, NO_GRAVITY);
    const PxReal t0 = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    const PxReal t1 = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 1);
    const PxReal t2 = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 2);
    immediate::PxReleaseArticulation(x);

    const bool setup = set && PxAbs(before - 0.1f) < 1e-5f;
    const bool pass = setup && PxAbs(t0 - 0.11f) < 1e-5f && PxAbs(t1 - 0.22f) < 1e-5f && PxAbs(t2 - 0.33f) < 1e-5f;
    printf("[%s] C revolute -> spherical (1 -> 3 dofs) with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData call: setup check %.4f rad with one dof (expected 0.1); "
        "drive targets after the change %.4f / %.4f / %.4f rad (expected 0.11 / 0.22 / 0.33)\n",
        verdict(pass, setup), before, t0, t1, t2);
    return pass;
}

static bool caseMotionAfterGrowth(bool tgs)   // D, D2
{
    const char* name = tgs ? "D2" : "D";
    const Joint start[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    const Joint built[2] = { joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE), start[1] };
    PxArticulationLinkHandle hx[3], hy[3];
    const PxArticulationHandle x = createChain(start, 2, hx);   // grows its first joint
    const PxArticulationHandle y = createChain(built, 2, hy);   // built with the final structure
    if (!x || !y)
    {
        printf("[SETUP-INVALID] %s: articulation creation failed\n", name);
        return false;
    }
    step(x, tgs, NO_GRAVITY);
    step(y, tgs, NO_GRAVITY);
    const bool changed = setJoint(hx[1], built[0]);
    for (int s = 0; s < 30; ++s)
    {
        step(x, tgs, GRAVITY);
        step(y, tgs, GRAVITY);
    }
    const PxVec3 x1 = linkPosition(hx[1]);
    const PxVec3 x2 = linkPosition(hx[2]);
    const PxVec3 y1 = linkPosition(hy[1]);
    const PxVec3 y2 = linkPosition(hy[2]);
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(y);

    const PxReal moved = (y2 - PxVec3(2.0f, 0.0f, 0.0f)).magnitude();
    const PxReal d1 = (x1 - y1).magnitude();
    const PxReal d2 = (x2 - y2).magnitude();
    const bool setup = changed && moved > 0.05f;
    const bool pass = setup && d1 < 1e-4f && d2 < 1e-4f;
    printf("[%s] %s (%s) first joint revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity: setup check the chain built spherical moved its second link %.4f m (expected more than 0.05); "
        "the changed chain's links are %.6f m and %.6f m from the built chain's (expected below 0.0001); second link changed (%.4f, %.4f, %.4f) m, built (%.4f, %.4f, %.4f) m\n",
        verdict(pass, setup), name, tgs ? "TGS" : "PGS", moved, d1, d2, x2.x, x2.y, x2.z, y2.x, y2.y, y2.z);
    return pass;
}

static bool caseStateBehindChange(bool grow)   // E, E2
{
    const char* name = grow ? "E" : "E2";
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    const Joint second = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    const Joint start[2] = { grow ? revolute : spherical, second };
    const Joint built[2] = { grow ? spherical : revolute, second };
    const PxU32 dofBefore = grow ? 1 : 3;   // the second joint's dof in the changing chain before the change
    const PxU32 dofAfter = grow ? 3 : 1;    // ... after it, the same as in the chain built with the final structure
    PxArticulationLinkHandle hx[3], hz[3];
    const PxArticulationHandle x = createChain(start, 2, hx);
    const PxArticulationHandle z = createChain(built, 2, hz);
    if (!x || !z)
    {
        printf("[SETUP-INVALID] %s: articulation creation failed\n", name);
        return false;
    }
    step(x, false, NO_GRAVITY);
    step(z, false, NO_GRAVITY);

    // the second joint: position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad
    const PxArticulationCacheFlag::Enum what[4] = { PxArticulationCacheFlag::ePOSITION, PxArticulationCacheFlag::eVELOCITY, PxArticulationCacheFlag::eFORCE, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS };
    const PxReal value[4] = { 0.5f, 0.7f, 1.5f, 0.25f };
    for (PxU32 i = 0; i < 4; ++i)
    {
        writeDof(x, what[i], dofBefore, value[i]);
        writeDof(z, what[i], dofAfter, value[i]);
    }
    const bool changed = setJoint(hx[1], built[0]);
    step(x, false, NO_GRAVITY);
    step(z, false, NO_GRAVITY);

    PxReal vx[4], vz[4];
    PxReal worst = 0.0f;
    for (PxU32 i = 0; i < 4; ++i)
    {
        vx[i] = readDof(x, what[i], dofAfter);
        vz[i] = readDof(z, what[i], dofAfter);
        const PxReal d = PxAbs(vx[i] - vz[i]);
        if (d > worst || d != d)
            worst = d;
    }
    const PxReal dLink = (linkPosition(hx[2]) - linkPosition(hz[2])).magnitude();
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(z);

    const bool setup = changed && PxAbs(vz[0] - 0.5f) < 0.1f && PxAbs(vz[1] - 0.7f) < 0.5f && PxAbs(vz[2] - 1.5f) < 1e-6f && PxAbs(vz[3] - 0.25f) < 1e-6f;
    const bool pass = setup && worst < 1e-5f && dLink < 1e-4f;
    printf("[%s] %s first joint %s (%s dofs) while the second joint holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad: "
        "setup check the chain built with the final structure reads %.4f rad, %.4f rad/s, %.4f N m, %.4f rad after one step (expected about 0.5, about 0.7, exactly 1.5, exactly 0.25); "
        "the changed chain reads %.4f rad, %.4f rad/s, %.4f N m, %.4f rad (largest difference %.6f, expected below 0.00001), its second link is %.6f m from the built chain's (expected below 0.0001)\n",
        verdict(pass, setup), name, grow ? "revolute -> spherical" : "spherical -> revolute", grow ? "1 -> 3" : "3 -> 1",
        vz[0], vz[1], vz[2], vz[3], vx[0], vx[1], vx[2], vx[3], worst, dLink);
    return pass;
}

static bool caseNewAxisStartsAtZero()   // F1
{
    const Joint twist = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint swing2 = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createChain(&twist, 1, h);
    if (!x)
    {
        printf("[SETUP-INVALID] F1: articulation creation failed\n");
        return false;
    }
    step(x, false, NO_GRAVITY);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 0, 0.3f);
    const PxReal written = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const bool changed = setJoint(h[1], swing2);
    step(x, false, NO_GRAVITY);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    immediate::PxReleaseArticulation(x);

    const bool setup = changed && PxAbs(written - 0.3f) < 1e-5f;
    const bool pass = setup && PxAbs(position) < 1e-5f;
    printf("[%s] F1 revolute joint moved from twist to swing2 (one dof before and after): setup check twist position %.4f rad before the change (expected 0.3); "
        "swing2 position after one step without gravity %.4f rad (expected 0: a newly freed axis starts at zero, as it does for an articulation added to a scene)\n",
        verdict(pass, setup), written, position);
    return pass;
}

static bool caseMotionAfterAxisChange()   // F2
{
    const Joint twist = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint swing2 = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    PxArticulationLinkHandle hx[2], hy[2];
    const PxArticulationHandle x = createChain(&twist, 1, hx);    // moved from twist to swing2
    const PxArticulationHandle y = createChain(&swing2, 1, hy);   // built on swing2
    if (!x || !y)
    {
        printf("[SETUP-INVALID] F2: articulation creation failed\n");
        return false;
    }
    step(x, false, NO_GRAVITY);
    step(y, false, NO_GRAVITY);
    const bool changed = setJoint(hx[1], swing2);
    for (int s = 0; s < 30; ++s)
    {
        step(x, false, GRAVITY);
        step(y, false, GRAVITY);
    }
    const PxVec3 px = linkPosition(hx[1]);
    const PxVec3 py = linkPosition(hy[1]);
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(y);

    const PxReal moved = (py - PxVec3(1.0f, 0.0f, 0.0f)).magnitude();
    const PxReal d = (px - py).magnitude();
    const bool setup = changed && moved > 0.05f;
    const bool pass = setup && d < 1e-4f;
    printf("[%s] F2 revolute joint moved from twist to swing2, then 30 steps under gravity: setup check the joint built on swing2 moved its link %.4f m (expected more than 0.05); "
        "the moved joint's link is %.6f m from it (expected below 0.0001); link of the moved joint (%.4f, %.4f, %.4f) m, of the built joint (%.4f, %.4f, %.4f) m\n",
        verdict(pass, setup), moved, d, px.x, px.y, px.z, py.x, py.y, py.z);
    return pass;
}

static bool caseCacheTargetsSurviveJointData()   // G
{
    const Joint joints[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    PxArticulationLinkHandle h[3];
    const PxArticulationHandle x = createChain(joints, 2, h);
    if (!x)
    {
        printf("[SETUP-INVALID] G: articulation creation failed\n");
        return false;
    }
    step(x, false, NO_GRAVITY);
    // the first joint's target through the cache (dof 0), then the second joint's target through PxSetJointData (dof 1)
    writeDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0, 0.4f);
    const PxReal written = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    PxArticulationJointDataRC data;
    bool set = immediate::PxGetJointData(h[2], data);
    data.targetPos[PxArticulationAxis::eSWING2] = 0.2f;
    set = set && immediate::PxSetJointData(h[2], data);
    const PxReal secondAtOnce = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 1);
    const PxReal firstAtOnce = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    step(x, false, NO_GRAVITY);
    const PxReal first = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    const PxReal second = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 1);
    immediate::PxReleaseArticulation(x);

    const bool setup = set && PxAbs(written - 0.4f) < 1e-6f;
    const bool pass = setup && PxAbs(secondAtOnce - 0.2f) < 1e-6f && PxAbs(firstAtOnce - 0.4f) < 1e-6f && PxAbs(first - 0.4f) < 1e-6f && PxAbs(second - 0.2f) < 1e-6f;
    printf("[%s] G drive targets: setup check the first joint's target %.4f rad right after PxApplyArticulationCache (expected 0.4); "
        "right after PxSetJointData changed the second joint's target, the second joint reads %.4f rad (expected 0.2) and the first %.4f rad (expected 0.4); "
        "after one step the first reads %.4f rad (expected 0.4) and the second %.4f rad (expected 0.2)\n",
        verdict(pass, setup), written, secondAtOnce, firstAtOnce, first, second);
    return pass;
}

static bool caseNoLeakOnDofChanges()   // H
{
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    const Joint second = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    const Joint joints[2] = { revolute, second };
    PxArticulationLinkHandle h[3];
    const PxArticulationHandle x = createChain(joints, 2, h);
    if (!x)
    {
        printf("[SETUP-INVALID] H: articulation creation failed\n");
        return false;
    }
    step(x, false, NO_GRAVITY);
    long long liveAfter2 = 0;
    long long liveAfter10 = 0;
    bool changed = true;
    for (int cycle = 1; cycle <= 10; ++cycle)
    {
        // two changes of the dof total per cycle: 2 -> 4 -> 2 dofs
        changed = setJoint(h[1], spherical) && changed;
        step(x, false, NO_GRAVITY);
        changed = setJoint(h[1], revolute) && changed;
        step(x, false, NO_GRAVITY);
        if (cycle == 2)
            liveAfter2 = gAllocator.live();
        if (cycle == 10)
            liveAfter10 = gAllocator.live();
    }
    immediate::PxReleaseArticulation(x);

    const bool setup = changed && liveAfter2 > 0;
    const bool pass = setup && liveAfter10 == liveAfter2;
    printf("[%s] H 10 cycles of revolute -> spherical -> revolute on the first joint (20 changes of the dof total): live allocations after cycle 2: %lld, after cycle 10: %lld "
        "(expected equal; the difference is %lld allocations over 16 changes)\n",
        verdict(pass, setup), liveAfter2, liveAfter10, liveAfter10 - liveAfter2);
    return pass;
}

static bool caseD() { return caseMotionAfterGrowth(false); }
static bool caseD2() { return caseMotionAfterGrowth(true); }
static bool caseE() { return caseStateBehindChange(true); }
static bool caseE2() { return caseStateBehindChange(false); }

// For the animation: the pose of links 1 and 2 (position and half axis in the XY plane; every link is 1 m long along X).
static void writeLinks(FILE* f, const PxArticulationLinkHandle* h)
{
    for (PxU32 k = 1; k <= 2; ++k)
    {
        PxArticulationLinkDerivedDataRC data;
        immediate::PxGetLinkData(h[k], data);
        const PxVec3 a = data.pose.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
        fprintf(f, ",%.6f,%.6f,%.6f,%.6f", data.pose.p.x, data.pose.p.y, a.x, a.y);
    }
}

// Case D with 90 steps under gravity after the change instead of 30: the changed chain, then the chain built spherical.
static void recordD(FILE* f)
{
    const Joint start[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    const Joint final_[2] = { joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE), start[1] };
    PxArticulationLinkHandle hx[3], hy[3];
    const PxArticulationHandle x = createChain(start, 2, hx);
    const PxArticulationHandle y = createChain(final_, 2, hy);
    step(x, false, NO_GRAVITY);
    step(y, false, NO_GRAVITY);
    setJoint(hx[1], final_[0]);
    fprintf(f, "step,x1,y1,hx1,hy1,x2,y2,hx2,hy2,rx1,ry1,rhx1,rhy1,rx2,ry2,rhx2,rhy2\n");
    for (int s = 1; s <= 90; ++s)
    {
        step(x, false, GRAVITY);
        step(y, false, GRAVITY);
        fprintf(f, "%d", s);
        writeLinks(f, hx);
        writeLinks(f, hy);
        fprintf(f, "\n");
    }
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(y);
}

// Case E with only the second joint's position (0.5 rad) and velocity (0.7 rad/s), no gravity: 30 steps, the change of the first joint
// (revolute -> spherical) before step 31, 60 more steps. The second joint's position and velocity end each row.
static void recordE(FILE* f)
{
    const Joint start[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    PxArticulationLinkHandle h[3];
    const PxArticulationHandle x = createChain(start, 2, h);
    step(x, false, NO_GRAVITY);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 1, 0.5f);
    writeDof(x, PxArticulationCacheFlag::eVELOCITY, 1, 0.7f);
    fprintf(f, "step,x1,y1,hx1,hy1,x2,y2,hx2,hy2,q2,v2\n");
    for (int s = 1; s <= 90; ++s)
    {
        if (s == 31)
            setJoint(h[1], spherical);
        step(x, false, NO_GRAVITY);
        const PxU32 dof2 = s <= 30 ? 1 : 3;
        fprintf(f, "%d", s);
        writeLinks(f, h);
        fprintf(f, ",%.6f,%.6f\n", readDof(x, PxArticulationCacheFlag::ePOSITION, dof2), readDof(x, PxArticulationCacheFlag::eVELOCITY, dof2));
    }
    immediate::PxReleaseArticulation(x);
}

static bool wanted(int argc, char** argv, const char* name)
{
    if (argc <= 1)
        return true;
    for (int i = 1; i < argc; ++i)
    {
        if (strcmp(argv[i], name) == 0)
            return true;
    }
    return false;
}

int main(int argc, char** argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);   // unbuffered: the lines of earlier cases reach a redirected log even if a later case crashes
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrorCallback);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale(), false, NULL);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        if (!strcmp(argv[2], "D"))
            recordD(f);
        else if (!strcmp(argv[2], "E"))
            recordE(f);
        fclose(f);
        physics->release();
        foundation->release();
        return 0;
    }

    struct Case
    {
        const char* name;
        bool (*run)();
    };
    static const Case cases[] = {
        { "C", caseTargetsAfterGrowth },
        { "D", caseD },
        { "D2", caseD2 },
        { "E", caseE },
        { "E2", caseE2 },
        { "F1", caseNewAxisStartsAtZero },
        { "F2", caseMotionAfterAxisChange },
        { "G", caseCacheTargetsSurviveJointData },
        { "H", caseNoLeakOnDofChanges },
    };
    int run = 0;
    int failed = 0;
    for (const Case& c : cases)
    {
        if (!wanted(argc, argv, c.name))
            continue;
        ++run;
        if (!c.run())
            ++failed;
    }
    printf("%d/%d cases passed\n", run - failed, run);

    physics->release();
    foundation->release();
    return failed;
}
