// Immediate mode: PxSetJointData() changes to the unlocked axes of a joint, and drive targets.
// PxSetJointData() records a joint change, and the next PxComputeUnconstrainedVelocities() / PxComputeUnconstrainedVelocitiesTGS() applies
// it in FeatherstoneArticulation::jcalc<true>(). When the unlocked axes of a joint change, and with them the dof layout of the articulation,
// jcalc<true>() lays the dofs out again without carrying any per-dof value across and without recomputing the motion matrices. Cases
// (arguments: the names of the cases to run; default: all; exit code: the number of failed cases):
//   C   drive targets set in the same PxSetJointData() call as a dof growth (revolute -> spherical, 1 -> 3 dofs)
//   D   after that growth, 30 steps under gravity against a chain built spherical from the start (PGS)
//   D2  the same through the TGS entry points
//   E   position, velocity, force and drive target of the joint behind a dof growth
//   E2  the same for a dof shrink (spherical -> revolute, 3 -> 1 dofs)
//   F1  a revolute joint moved from twist to swing2 (one dof before and after): the position of swing2
//   F2  after that axis change, 30 steps under gravity against a joint built on swing2
//   G   a drive target written through PxApplyArticulationCache(), then another joint's target changed through PxSetJointData()
//   H   10 cycles of revolute -> spherical -> revolute: allocations alive
//   I   a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), against a joint built without swing1 (PGS)
//   J   the same through the TGS entry points
//   K   a drive target written through PxApplyArticulationCache(), read with PxGetJointData() and set back to 0 with PxSetJointData()
//   L   a spherical joint with twist locked holds a turn about twist, which its joint positions do not show; then the joint before it, turned
//       0.3 rad about twist, moves from twist to swing2: that joint's link is placed from its new joint position, and the spherical joint's
//       link keeps its pose relative to it
// Every case compares with an articulation built with the final structure from the start, or with values it wrote itself, and first checks
// its own setup: a case whose setup did not take prints SETUP-INVALID instead of PASS or FAIL.
#include "PxPhysicsAPI.h"
#include "PxImmediateMode.h"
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

// prints the verdict line, and the empty line that ends the case
static bool verdict(bool pass, bool setup)
{
    printf("  => %s\n\n", pass ? "PASS" : (setup ? "FAIL" : "SETUP-INVALID (the setup did not take; nothing was tested)"));
    return pass;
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

static PxTransform linkPose(const PxArticulationLinkHandle& link)
{
    PxArticulationLinkDerivedDataRC data;
    immediate::PxGetLinkData(link, data);
    return data.pose;
}

// the angle of the rotation from a to b (rad)
static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat r = a.getConjugate() * b;
    return 2.0f * PxAtan2(r.getImaginaryPart().magnitude(), PxAbs(r.w));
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

static PxArticulationJointType::Enum jointType(const PxArticulationLinkHandle& link)
{
    PxArticulationJointDataRC data;
    return immediate::PxGetJointData(link, data) ? data.type : PxArticulationJointType::eUNDEFINED;
}

// ---- cases ----------------------------------------------------------------------------------------------------------------------------

static bool caseC()
{
    printf("C  revolute -> spherical (1 -> 3 dofs), with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData() call\n");
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createChain(&revolute, 1, h);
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

    printf("  setup: drive target %.4f rad before the change (expected 0.1)\n", before);
    printf("  drive targets after the change: %.4f / %.4f / %.4f rad (expected 0.11 / 0.22 / 0.33)\n", t0, t1, t2);
    const bool setup = set && PxAbs(before - 0.1f) < 1e-5f;
    return verdict(setup && PxAbs(t0 - 0.11f) < 1e-5f && PxAbs(t1 - 0.22f) < 1e-5f && PxAbs(t2 - 0.33f) < 1e-5f, setup);
}

static bool caseMotionAfterGrowth(bool tgs)   // D, D2
{
    printf("%s (%s) joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity, against a chain built spherical\n", tgs ? "D2" : "D ", tgs ? "TGS" : "PGS");
    const Joint start[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    const Joint built[2] = { joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE), start[1] };
    PxArticulationLinkHandle hx[3], hy[3];
    const PxArticulationHandle x = createChain(start, 2, hx);   // grows its first joint
    const PxArticulationHandle y = createChain(built, 2, hy);   // built with the final structure
    step(x, tgs, NO_GRAVITY);
    step(y, tgs, NO_GRAVITY);
    const bool changed = setJoint(hx[1], built[0]);
    for (int s = 0; s < 30; ++s)
    {
        step(x, tgs, GRAVITY);
        step(y, tgs, GRAVITY);
    }
    const PxVec3 x1 = linkPose(hx[1]).p, x2 = linkPose(hx[2]).p, y1 = linkPose(hy[1]).p, y2 = linkPose(hy[2]).p;
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(y);

    const PxReal moved = (y2 - PxVec3(2.0f, 0.0f, 0.0f)).magnitude();
    const PxReal d1 = (x1 - y1).magnitude(), d2 = (x2 - y2).magnitude();
    printf("  setup: the built chain moved link 2 by %.4f m (expected more than 0.05)\n", moved);
    printf("  link 2: changed chain (%.4f, %.4f, %.4f) m, built chain (%.4f, %.4f, %.4f) m; links 1 and 2 are %.6f m and %.6f m apart (expected below 0.0001)\n",
        x2.x, x2.y, x2.z, y2.x, y2.y, y2.z, d1, d2);
    const bool setup = changed && moved > 0.05f;
    return verdict(setup && d1 < 1e-4f && d2 < 1e-4f, setup);
}

static bool caseStateBehindChange(bool grow)   // E, E2
{
    printf("%s joint 1 %s (%s dofs) while joint 2 holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad\n",
        grow ? "E " : "E2", grow ? "revolute -> spherical" : "spherical -> revolute", grow ? "1 -> 3" : "3 -> 1");
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    const Joint second = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    const Joint start[2] = { grow ? revolute : spherical, second };
    const Joint built[2] = { grow ? spherical : revolute, second };
    const PxU32 dofBefore = grow ? 1 : 3;   // joint 2's dof in the changing chain before the change
    const PxU32 dofAfter = grow ? 3 : 1;    // ... after it, the same as in the chain built with the final structure
    PxArticulationLinkHandle hx[3], hz[3];
    const PxArticulationHandle x = createChain(start, 2, hx);
    const PxArticulationHandle z = createChain(built, 2, hz);
    step(x, false, NO_GRAVITY);
    step(z, false, NO_GRAVITY);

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
    const PxReal dLink = (linkPose(hx[2]).p - linkPose(hz[2]).p).magnitude();
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(z);

    printf("  setup: the chain built with the final structure reads %.4f rad, %.4f rad/s, %.4f N m, %.4f rad after one step (expected about 0.5, about 0.7, 1.5, 0.25)\n",
        vz[0], vz[1], vz[2], vz[3]);
    printf("  changed chain: %.4f rad, %.4f rad/s, %.4f N m, %.4f rad (largest difference %.6f, expected below 0.00001); link 2 is %.6f m from the built chain's (expected below 0.0001)\n",
        vx[0], vx[1], vx[2], vx[3], worst, dLink);
    const bool setup = changed && PxAbs(vz[0] - 0.5f) < 0.1f && PxAbs(vz[1] - 0.7f) < 0.5f && PxAbs(vz[2] - 1.5f) < 1e-6f && PxAbs(vz[3] - 0.25f) < 1e-6f;
    return verdict(setup && worst < 1e-5f && dLink < 1e-4f, setup);
}

static bool caseF1()
{
    printf("F1 revolute joint moved from twist to swing2 (one dof before and after)\n");
    const Joint twist = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint swing2 = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createChain(&twist, 1, h);
    step(x, false, NO_GRAVITY);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 0, 0.3f);
    const PxReal written = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const bool changed = setJoint(h[1], swing2);
    step(x, false, NO_GRAVITY);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    immediate::PxReleaseArticulation(x);

    printf("  setup: twist position %.4f rad before the change (expected 0.3)\n", written);
    printf("  swing2 position after one step without gravity: %.4f rad (expected 0, as for every axis when immediate mode creates an articulation)\n", position);
    const bool setup = changed && PxAbs(written - 0.3f) < 1e-5f;
    return verdict(setup && PxAbs(position) < 1e-5f, setup);
}

static bool caseF2()
{
    printf("F2 revolute joint moved from twist to swing2, then 30 steps under gravity, against a joint built on swing2\n");
    const Joint twist = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint swing2 = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    PxArticulationLinkHandle hx[2], hy[2];
    const PxArticulationHandle x = createChain(&twist, 1, hx);    // moved from twist to swing2
    const PxArticulationHandle y = createChain(&swing2, 1, hy);   // built on swing2
    step(x, false, NO_GRAVITY);
    step(y, false, NO_GRAVITY);
    const bool changed = setJoint(hx[1], swing2);
    for (int s = 0; s < 30; ++s)
    {
        step(x, false, GRAVITY);
        step(y, false, GRAVITY);
    }
    const PxVec3 px = linkPose(hx[1]).p, py = linkPose(hy[1]).p;
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(y);

    const PxReal moved = (py - PxVec3(1.0f, 0.0f, 0.0f)).magnitude();
    const PxReal d = (px - py).magnitude();
    printf("  setup: the joint built on swing2 moved its link %.4f m (expected more than 0.05)\n", moved);
    printf("  link: moved joint (%.4f, %.4f, %.4f) m, built joint (%.4f, %.4f, %.4f) m, %.6f m apart (expected below 0.0001)\n", px.x, px.y, px.z, py.x, py.y, py.z, d);
    const bool setup = changed && moved > 0.05f;
    return verdict(setup && d < 1e-4f, setup);
}

static bool caseG()
{
    printf("G  joint 1's drive target written through PxApplyArticulationCache(), then joint 2's target changed through PxSetJointData()\n");
    const Joint joints[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    PxArticulationLinkHandle h[3];
    const PxArticulationHandle x = createChain(joints, 2, h);
    step(x, false, NO_GRAVITY);
    writeDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0, 0.4f);
    const PxReal written = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    PxArticulationJointDataRC data;
    bool set = immediate::PxGetJointData(h[2], data);
    data.targetPos[PxArticulationAxis::eSWING2] = 0.2f;
    set = set && immediate::PxSetJointData(h[2], data);
    const PxReal secondAtOnce = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 1);
    step(x, false, NO_GRAVITY);
    const PxReal first = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    const PxReal second = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 1);
    immediate::PxReleaseArticulation(x);

    printf("  setup: joint 1's target reads %.4f rad right after PxApplyArticulationCache() (expected 0.4)\n", written);
    printf("  right after PxSetJointData() joint 2's target reads %.4f rad (expected 0.2); after one step joint 1 %.4f rad (expected 0.4), joint 2 %.4f rad (expected 0.2)\n",
        secondAtOnce, first, second);
    const bool setup = set && PxAbs(written - 0.4f) < 1e-6f;
    return verdict(setup && PxAbs(secondAtOnce - 0.2f) < 1e-6f && PxAbs(first - 0.4f) < 1e-6f && PxAbs(second - 0.2f) < 1e-6f, setup);
}

static bool caseH()
{
    printf("H  10 cycles of revolute -> spherical -> revolute on joint 1 (20 changes of the dof total)\n");
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    const Joint joints[2] = { revolute, joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE) };
    PxArticulationLinkHandle h[3];
    const PxArticulationHandle x = createChain(joints, 2, h);
    step(x, false, NO_GRAVITY);
    long long liveAfter2 = 0, liveAfter10 = 0;
    bool changed = true;
    for (int cycle = 1; cycle <= 10; ++cycle)
    {
        changed = setJoint(h[1], spherical) && jointType(h[1]) == PxArticulationJointType::eSPHERICAL && changed;
        step(x, false, NO_GRAVITY);
        changed = setJoint(h[1], revolute) && jointType(h[1]) == PxArticulationJointType::eREVOLUTE && changed;
        step(x, false, NO_GRAVITY);
        if (cycle == 2)
            liveAfter2 = gAllocator.live();
        if (cycle == 10)
            liveAfter10 = gAllocator.live();
    }
    immediate::PxReleaseArticulation(x);

    printf("  setup: every change read back as the joint type it set (%s)\n", changed ? "yes" : "no");
    printf("  allocations alive after cycle 2: %lld, after cycle 10: %lld (expected equal)\n", liveAfter2, liveAfter10);
    return verdict(changed && liveAfter10 == liveAfter2, changed);
}

static bool caseLockedRotation(bool tgs)   // I, J
{
    printf("%s (%s) spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), against a joint built with twist and swing2\n", tgs ? "J " : "I ", tgs ? "TGS" : "PGS");
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    const Joint built = joint(PxArticulationJointType::eSPHERICAL, FREE, LOCKED, FREE);
    PxArticulationLinkHandle hx[2], hy[2];
    const PxArticulationHandle x = createChain(&spherical, 1, hx);
    const PxArticulationHandle y = createChain(&built, 1, hy);
    step(x, tgs, NO_GRAVITY);
    step(y, tgs, NO_GRAVITY);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 1, 0.4f);   // swing1, the second of the three dofs
    step(x, tgs, NO_GRAVITY);
    const PxReal rotated = angleBetween(PxQuat(PxIdentity), linkPose(hx[1]).q);
    const bool changed = setJoint(hx[1], built);
    for (int s = 0; s < 30; ++s)
    {
        step(x, tgs, NO_GRAVITY);
        step(y, tgs, NO_GRAVITY);
    }
    const PxTransform px = linkPose(hx[1]), py = linkPose(hy[1]);
    immediate::PxReleaseArticulation(x);
    immediate::PxReleaseArticulation(y);

    const PxReal angle = angleBetween(px.q, py.q), d = (px.p - py.p).magnitude();
    printf("  setup: the link is rotated %.4f rad before the change (expected 0.4)\n", rotated);
    printf("  after 30 steps without gravity the link is rotated %.4f rad from the built joint's link and %.6f m away (expected below 0.0001 rad and 0.0001 m)\n", angle, d);
    const bool setup = changed && PxAbs(rotated - 0.4f) < 1e-4f;
    return verdict(setup && angle < 1e-4f && d < 1e-4f, setup);
}

static bool caseK()
{
    printf("K  a drive target written through PxApplyArticulationCache(), read with PxGetJointData() and set back to 0 with PxSetJointData()\n");
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createChain(&revolute, 1, h);
    step(x, false, NO_GRAVITY);
    writeDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0, 0.4f);
    const PxReal written = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    PxArticulationJointDataRC data;
    bool set = immediate::PxGetJointData(h[1], data);
    const PxReal got = data.targetPos[PxArticulationAxis::eTWIST];
    data.targetPos[PxArticulationAxis::eTWIST] = 0.0f;
    set = set && immediate::PxSetJointData(h[1], data);
    step(x, false, NO_GRAVITY);
    const PxReal after = readDof(x, PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS, 0);
    immediate::PxReleaseArticulation(x);

    printf("  setup: the target reads %.4f rad through the cache (expected 0.4)\n", written);
    printf("  PxGetJointData() returns %.4f rad (expected 0.4); after setting 0 and one step the target reads %.4f rad (expected 0)\n", got, after);
    const bool setup = set && PxAbs(written - 0.4f) < 1e-6f;
    return verdict(setup && PxAbs(got - 0.4f) < 1e-6f && PxAbs(after) < 1e-6f, setup);
}

static bool caseL()
{
    printf("L  joint 2, spherical with twist locked, holds a turn about twist; then joint 1, turned about twist, moves from twist to swing2\n");
    const Joint start[2] = { joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), joint(PxArticulationJointType::eSPHERICAL, LOCKED, FREE, FREE) };
    PxArticulationLinkHandle h[3];
    const PxArticulationHandle x = createChain(start, 2, h);
    step(x, false, NO_GRAVITY);
    // +90 degrees about swing1, +90 about swing2, -90 about swing1, one second each: joint 2's link ends turned about 1.5 rad about twist;
    // then joint 1 turns at 0.3 rad/s about twist for one second
    const PxU32 dofs[4] = { 1, 2, 1, 0 };   // joint 1's twist is dof 0, joint 2's swing1 and swing2 are dofs 1 and 2
    const PxReal speeds[4] = { PxHalfPi, PxHalfPi, -PxHalfPi, 0.3f };
    for (int phase = 0; phase < 4; ++phase)
    {
        for (PxU32 dof = 0; dof < 3; ++dof)
            writeDof(x, PxArticulationCacheFlag::eVELOCITY, dof, dof == dofs[phase] ? speeds[phase] : 0.0f);
        for (int s = 0; s < 60; ++s)
            step(x, false, NO_GRAVITY);
    }
    for (PxU32 dof = 0; dof < 3; ++dof)
        writeDof(x, PxArticulationCacheFlag::eVELOCITY, dof, 0.0f);
    step(x, false, NO_GRAVITY);
    const PxReal link1Before = angleBetween(linkPose(h[0]).q, linkPose(h[1]).q);
    const PxTransform before = linkPose(h[1]).transformInv(linkPose(h[2]));   // link 2 relative to link 1
    const PxReal swing1 = readDof(x, PxArticulationCacheFlag::ePOSITION, 1), swing2 = readDof(x, PxArticulationCacheFlag::ePOSITION, 2);
    const bool changed = setJoint(h[1], joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE));
    step(x, false, NO_GRAVITY);
    const PxReal link1After = angleBetween(linkPose(h[0]).q, linkPose(h[1]).q);
    const PxTransform after = linkPose(h[1]).transformInv(linkPose(h[2]));
    immediate::PxReleaseArticulation(x);

    const PxReal turned = angleBetween(PxQuat(PxIdentity), before.q), aboutTwist = 2.0f * PxAtan2(PxAbs(before.q.x), PxAbs(before.q.w));
    const PxReal angle = angleBetween(before.q, after.q), d = (after.p - before.p).magnitude();
    printf("  setup: link 1 is turned %.4f rad from the root (expected about 0.3)\n", link1Before);
    printf("  setup: link 2 is turned %.4f rad from link 1, %.4f rad of it about twist (expected more than 1); joint 2's swing positions read %.4f and %.4f rad\n",
        turned, aboutTwist, swing1, swing2);
    printf("  after the change and one step without gravity:\n");
    printf("    link 1 is turned %.6f rad from the root (expected below 0.0001: it is placed from its new joint position, swing2 at 0, as in F1)\n", link1After);
    printf("    link 2 turned %.6f rad and moved %.6f m relative to link 1 (expected below 0.0001: its joint did not change)\n", angle, d);
    const bool setup = changed && aboutTwist > 1.0f && link1Before > 0.2f;
    return verdict(setup && link1After < 1e-4f && angle < 1e-4f && d < 1e-4f, setup);
}

static bool caseD() { return caseMotionAfterGrowth(false); }
static bool caseD2() { return caseMotionAfterGrowth(true); }
static bool caseE() { return caseStateBehindChange(true); }
static bool caseE2() { return caseStateBehindChange(false); }
static bool caseI() { return caseLockedRotation(false); }
static bool caseJ() { return caseLockedRotation(true); }

int main(int argc, char** argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);   // unbuffered: the lines of earlier cases reach a redirected log even if a later case crashes
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrorCallback);
    struct Case
    {
        const char* name;
        bool (*run)();
    };
    static const Case cases[] = { { "C", caseC }, { "D", caseD }, { "D2", caseD2 }, { "E", caseE }, { "E2", caseE2 }, { "F1", caseF1 }, { "F2", caseF2 },
        { "G", caseG }, { "H", caseH }, { "I", caseI }, { "J", caseJ }, { "K", caseK }, { "L", caseL } };
    int run = 0, failed = 0;
    for (const Case& c : cases)
    {
        bool wanted = argc < 2;
        for (int i = 1; i < argc; ++i)
            wanted = wanted || !strcmp(argv[i], c.name);
        if (!wanted)
            continue;
        ++run;
        if (!c.run())
            ++failed;
    }
    printf("%d/%d cases passed\n", run - failed, run);
    foundation->release();
    return failed;
}
