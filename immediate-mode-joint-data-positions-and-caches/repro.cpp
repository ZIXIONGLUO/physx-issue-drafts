// Immediate mode: joint positions, joint velocities and caches. The joint positions and velocities given in PxArticulationJointDataRC never
// reach the simulation, the cache calls ignore the joint changes PxSetJointData() recorded, and a cache made for another dof layout is used
// without an error. Fixed base, no gravity, one link 1 m long along x. Arguments: the names of the cases to run (default: all); the exit code
// is the number of failed cases.
//   S1   a revolute joint about z created at 0.5 rad and 0.7 rad/s (its link placed at 0.5 rad)
//   S1s  the same with a spherical joint
//   S2   a revolute joint at rest, given 0.3 rad and -0.4 rad/s through PxSetJointData()
//   S3   a revolute joint moved from x to z, given 0.3 rad on z in the same PxSetJointData() call
//   S4   a spherical joint turning about swing1; swing1 locked for one step, then unlocked
//   T    the child frame turned 90 degrees through PxSetJointData(), then a position written through a cache
//   U    caches made before a change of the dof layout (3 -> 1 dofs, then 1 -> 3), used one step later
//   U2   a cache made before such a change, used right after the PxSetJointData() call
// A case whose setup did not take prints SETUP-INVALID instead of PASS or FAIL.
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

static PxDefaultAllocator gAllocator;
struct CountingErrorCallback : PxErrorCallback
{
    PxU32 count = 0;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static CountingErrorCallback gErrors;

static const PxArticulationMotion::Enum FREE = PxArticulationMotion::eFREE;
static const PxArticulationMotion::Enum LOCKED = PxArticulationMotion::eLOCKED;
static const PxVec3 Y_AXIS(0.0f, 1.0f, 0.0f);
static const PxVec3 Z_AXIS(0.0f, 0.0f, 1.0f);

// ends the case's last line with the verdict
static bool verdict(bool pass, bool setup)
{
    printf("  => %s\n", pass ? "PASS" : (setup ? "FAIL" : "SETUP-INVALID (the setup did not take; nothing was tested)"));
    return pass;
}

struct Joint
{
    PxArticulationJointType::Enum type;
    PxArticulationMotion::Enum motion[PxArticulationAxis::eCOUNT];
};

// joint type and angular motions, linear axes locked
static Joint joint(PxArticulationJointType::Enum type, PxArticulationMotion::Enum twist, PxArticulationMotion::Enum swing1, PxArticulationMotion::Enum swing2)
{
    const PxArticulationMotion::Enum motions[PxArticulationAxis::eCOUNT] = { twist, swing1, swing2, LOCKED, LOCKED, LOCKED };
    Joint j;
    j.type = type;
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
        j.motion[i] = motions[i];
    return j;
}

// A fixed base and one link, 1 m long along x, with its joint at (0.5, 0, 0). The joint is created with the given position and velocity
// on eSWING2 (rotation about z), and the link is placed turned by that position about z. All drive targets 0.
static PxArticulationHandle createOne(const Joint& j, PxReal swing2Position, PxReal swing2Velocity, PxArticulationLinkHandle* handles)
{
    PxArticulationDataRC data;
    data.flags = PxArticulationFlag::eFIX_BASE;
    PxArticulationCookie cookie = immediate::PxBeginCreateArticulationRC(data);
    PxArticulationLinkDataRC rootData;
    PxArticulationLinkCookie root = immediate::PxAddArticulationLink(cookie, NULL, rootData);
    PxArticulationLinkDataRC linkData;
    const PxQuat turn(swing2Position, Z_AXIS);
    linkData.pose = PxTransform(PxVec3(0.5f, 0.0f, 0.0f) + turn.rotate(PxVec3(0.5f, 0.0f, 0.0f)), turn);
    PxArticulationJointDataRC& jd = linkData.inboundJoint;
    jd.type = j.type;
    jd.parentPose = PxTransform(PxVec3(0.5f, 0.0f, 0.0f));
    jd.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f));
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
    {
        jd.motion[i] = j.motion[i];
        jd.targetPos[i] = 0.0f;
        jd.targetVel[i] = 0.0f;
    }
    jd.jointPos[PxArticulationAxis::eSWING2] = swing2Position;
    jd.jointVel[PxArticulationAxis::eSWING2] = swing2Velocity;
    immediate::PxAddArticulationLink(cookie, &root, linkData);
    return immediate::PxEndCreateArticulationRC(cookie, handles, 2);
}

// one step without contacts, as in SnippetImmediateArticulation
static void step(PxArticulationHandle articulation)
{
    const PxReal dt = 1.0f / 60.0f;
    PxArticulationHandle articulations[1] = { articulation };
    alignas(16) PxSpatialVector deltaV[16];
    immediate::PxComputeUnconstrainedVelocities(articulation, PxVec3(0.0f), dt, 1.0f);
    immediate::PxSolveConstraints(NULL, 0, NULL, NULL, NULL, NULL, 0, 4, 1, dt, 1.0f / dt, 1, articulations, NULL, deltaV);
    immediate::PxUpdateArticulationBodies(articulation, dt);
}

static PxReal readDof(PxArticulationHandle articulation, PxArticulationCacheFlag::Enum what, PxU32 dof)
{
    PxArticulationCache* cache = immediate::PxCreateArticulationCache(articulation);
    immediate::PxCopyInternalStateToArticulationCache(articulation, *cache, what);
    const PxReal value = (what == PxArticulationCacheFlag::ePOSITION ? cache->jointPosition : cache->jointVelocity)[dof];
    immediate::PxReleaseArticulationCache(*cache);
    return value;
}

static void writeDof(PxArticulationHandle articulation, PxArticulationCacheFlag::Enum what, PxU32 dof, PxReal value)
{
    PxArticulationCache* cache = immediate::PxCreateArticulationCache(articulation);
    immediate::PxCopyInternalStateToArticulationCache(articulation, *cache, what);
    (what == PxArticulationCacheFlag::ePOSITION ? cache->jointPosition : cache->jointVelocity)[dof] = value;
    immediate::PxApplyArticulationCache(articulation, *cache, what);
    immediate::PxReleaseArticulationCache(*cache);
}

static PxTransform linkPose(const PxArticulationLinkHandle& link)
{
    PxArticulationLinkDerivedDataRC data;
    immediate::PxGetLinkData(link, data);
    return data.pose;
}

// the rotation of q about a unit axis, in rad (q is expected to turn about that axis)
static PxReal rotationAbout(const PxQuat& q, const PxVec3& unitAxis)
{
    PxQuat d = q;
    if (d.w < 0.0f)
        d = -d;
    d.normalize();
    PxReal angle;
    PxVec3 axis;
    d.toRadiansAndUnitAxis(angle, axis);
    return angle * axis.dot(unitAxis);
}

// changes type and motions only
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

static bool caseCreatedWithPosition(bool spherical)   // S1, S1s
{
    const Joint j = spherical ? joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE) : joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    const PxU32 dof = spherical ? 2 : 0;   // swing2
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(j, 0.5f, 0.7f, h);
    const PxReal placed = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, dof);
    const PxReal velocity = readDof(x, PxArticulationCacheFlag::eVELOCITY, dof);
    step(x);
    const PxReal stepped = readDof(x, PxArticulationCacheFlag::ePOSITION, dof);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    PxArticulationJointDataRC d;
    const bool got = immediate::PxGetJointData(h[1], d);
    const PxReal reported = d.jointPos[PxArticulationAxis::eSWING2];
    immediate::PxReleaseArticulation(x);

    printf("%-4s a %s joint created at 0.5 rad and 0.7 rad/s about z (its link placed at %.4f rad)\n", spherical ? "S1s" : "S1",
        spherical ? "spherical" : "revolute", placed);
    printf("       right after: %.4f rad, %.4f rad/s (expected 0.5, 0.7)\n", position, velocity);
    printf("       one step later: joint %.4f rad, link %.4f rad, PxGetJointData() %.4f rad (expected above 0.505, all equal)", stepped, turned, reported);
    const bool setup = got && PxAbs(placed - 0.5f) < 1e-5f;
    return verdict(setup && PxAbs(position - 0.5f) < 1e-6f && PxAbs(velocity - 0.7f) < 1e-6f && stepped > 0.505f && PxAbs(turned - stepped) < 1e-4f &&
        PxAbs(reported - stepped) < 1e-6f, setup);
}

static bool caseSetPositionLater()   // S2
{
    printf("S2   a revolute joint at rest, given 0.3 rad and -0.4 rad/s about z through PxSetJointData()\n");
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE), 0.0f, 0.0f, h);
    step(x);
    PxArticulationJointDataRC d;
    immediate::PxGetJointData(h[1], d);
    d.jointPos[PxArticulationAxis::eSWING2] = 0.3f;
    d.jointVel[PxArticulationAxis::eSWING2] = -0.4f;
    immediate::PxSetJointData(h[1], d);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal velocity = readDof(x, PxArticulationCacheFlag::eVELOCITY, 0);
    step(x);
    const PxReal stepped = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    immediate::PxGetJointData(h[1], d);
    const PxReal reported = d.jointPos[PxArticulationAxis::eSWING2];
    immediate::PxReleaseArticulation(x);

    printf("       right after: %.4f rad, %.4f rad/s (expected 0.3, -0.4)\n", position, velocity);
    printf("       one step later: joint %.4f rad, link %.4f rad, PxGetJointData() %.4f rad (expected 0.28 to 0.295, all equal)", stepped, turned, reported);
    return verdict(PxAbs(position - 0.3f) < 1e-6f && PxAbs(velocity + 0.4f) < 1e-6f && stepped < 0.295f && stepped > 0.28f && PxAbs(turned - stepped) < 1e-4f &&
        PxAbs(reported - stepped) < 1e-6f, true);
}

static bool caseNewAxisTakesGivenPosition()   // S3
{
    printf("S3   a revolute joint moved from x to z, given 0.3 rad on z in the same PxSetJointData() call\n");
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), 0.0f, 0.0f, h);
    step(x);
    PxArticulationJointDataRC d;
    immediate::PxGetJointData(h[1], d);
    d.motion[PxArticulationAxis::eTWIST] = LOCKED;
    d.motion[PxArticulationAxis::eSWING2] = FREE;
    d.jointPos[PxArticulationAxis::eSWING2] = 0.3f;
    immediate::PxSetJointData(h[1], d);
    step(x);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    immediate::PxReleaseArticulation(x);

    printf("       one step later: joint %.4f rad, link %.4f rad about z (expected 0.3, 0.3)", position, turned);
    return verdict(PxAbs(position - 0.3f) < 1e-5f && PxAbs(turned - 0.3f) < 1e-4f, true);
}

static bool caseRelockedAxis()   // S4
{
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE), 0.0f, 0.0f, h);
    step(x);
    writeDof(x, PxArticulationCacheFlag::eVELOCITY, 1, 2.0f);   // swing1, the second of the three dofs
    step(x);
    const PxReal before = readDof(x, PxArticulationCacheFlag::eVELOCITY, 1);
    const bool locked = setJoint(h[1], joint(PxArticulationJointType::eSPHERICAL, FREE, LOCKED, FREE));
    step(x);
    const bool unlocked = setJoint(h[1], joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE));
    step(x);
    const PxReal after = readDof(x, PxArticulationCacheFlag::eVELOCITY, 1);
    immediate::PxReleaseArticulation(x);

    printf("S4   a spherical joint turning about swing1 at %.4f rad/s; swing1 locked for one step, then unlocked\n", before);
    printf("       one step later swing1 turns at %.4f rad/s (expected 0: nothing turned it while it was locked)", after);
    const bool setup = locked && unlocked && PxAbs(before - 2.0f) < 0.1f;
    return verdict(setup && PxAbs(after) < 1e-5f, setup);
}

static bool caseCacheWriteUsesNewJointFrame()   // T
{
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED), 0.0f, 0.0f, h);
    step(x);
    // The first cache write after the creation recomputes the joint frames whatever else happened (FeatherstoneArticulation starts with its
    // own jcalc flag set): write once before the frame change, so that the second write shows what a cache write does after one.
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 0, 0.0f);
    const PxReal before = rotationAbout(linkPose(h[1]).q, Y_AXIS);
    PxArticulationJointDataRC d;
    immediate::PxGetJointData(h[1], d);
    d.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f), PxQuat(PxHalfPi, Y_AXIS));
    immediate::PxSetJointData(h[1], d);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 0, 0.0f);   // places the link from the joint frames
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Y_AXIS);
    immediate::PxReleaseArticulation(x);

    printf("T    the child frame turned 90 degrees about y through PxSetJointData() (the link at %.4f rad), then a position written through a cache\n",
        before);
    printf("       the link is turned %.4f rad about y (expected -1.5708: placed with the new frame)", turned);
    const bool setup = PxAbs(before) < 1e-5f;
    return verdict(setup && PxAbs(turned + PxHalfPi) < 1e-4f, setup);
}

static bool caseStaleCaches()   // U
{
    printf("U    caches created before a joint change that altered the dof layout, used one step later\n");
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    const Joint revolute = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(spherical, 0.0f, 0.0f, h);
    step(x);

    // 3 -> 1 dofs
    PxArticulationCache* large = immediate::PxCreateArticulationCache(x);   // laid out for 3 dofs
    bool changed = setJoint(h[1], revolute);
    step(x);
    for (PxU32 i = 0; i < 3; ++i)
        large->jointPosition[i] = 7.0f;
    const PxQuat poseBefore = linkPose(h[1]).q;
    PxU32 errors = gErrors.count;
    immediate::PxCopyInternalStateToArticulationCache(x, *large, PxArticulationCacheFlag::ePOSITION);
    const PxU32 copyErrors = gErrors.count - errors;
    const PxReal copied[3] = { large->jointPosition[0], large->jointPosition[1], large->jointPosition[2] };
    for (PxU32 i = 0; i < 3; ++i)
        large->jointPosition[i] = 0.5f;
    errors = gErrors.count;
    immediate::PxApplyArticulationCache(x, *large, PxArticulationCacheFlag::ePOSITION);
    const PxU32 applyErrors = gErrors.count - errors;
    const PxQuat turn = poseBefore.getConjugate() * linkPose(h[1]).q;
    const PxReal turned = 2.0f * PxAtan2(turn.getImaginaryPart().magnitude(), PxAbs(turn.w));
    immediate::PxReleaseArticulationCache(*large);

    // 1 -> 3 dofs: in a cache laid out for 1 dof, jointForce and jointTargetPositions follow jointPosition in memory
    PxArticulationCache* small = immediate::PxCreateArticulationCache(x);
    changed = setJoint(h[1], spherical) && changed;
    step(x);
    small->jointPosition[0] = small->jointForce[0] = small->jointTargetPositions[0] = 7.0f;
    errors = gErrors.count;
    immediate::PxCopyInternalStateToArticulationCache(x, *small, PxArticulationCacheFlag::ePOSITION);
    const PxU32 growErrors = gErrors.count - errors;
    const PxReal smallAfter[3] = { small->jointPosition[0], small->jointForce[0], small->jointTargetPositions[0] };
    immediate::PxReleaseArticulationCache(*small);

    // a cache created after the changes
    PxArticulationCache* fresh = immediate::PxCreateArticulationCache(x);
    errors = gErrors.count;
    immediate::PxCopyInternalStateToArticulationCache(x, *fresh, PxArticulationCacheFlag::ePOSITION);
    const PxU32 freshErrors = gErrors.count - errors;
    immediate::PxReleaseArticulationCache(*fresh);
    immediate::PxReleaseArticulation(x);

    printf("       3 -> 1 dofs: copy %u error(s), 7 / 7 / 7 became %.4f / %.4f / %.4f; apply %u error(s), the link turned %.4f rad\n", copyErrors,
        copied[0], copied[1], copied[2], applyErrors, turned);
    printf("       1 -> 3 dofs: copy %u error(s), 7 / 7 / 7 (position, force, target of dof 0) became %.4f / %.4f / %.4f\n", growErrors, smallAfter[0],
        smallAfter[1], smallAfter[2]);
    printf("       a new cache: copy %u error(s) (expected 1 error for each stale cache, which then stays as it was, and 0 here)", freshErrors);
    return verdict(changed && copyErrors == 1 && copied[0] == 7.0f && copied[1] == 7.0f && copied[2] == 7.0f && applyErrors == 1 && turned < 1e-6f &&
        growErrors == 1 && smallAfter[0] == 7.0f && smallAfter[1] == 7.0f && smallAfter[2] == 7.0f && freshErrors == 0, changed);
}

static bool caseStaleCacheBeforeStep()   // U2
{
    printf("U2   a cache created before such a change (3 -> 1 dofs), used right after the PxSetJointData() call\n");
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE), 0.0f, 0.0f, h);
    step(x);
    PxArticulationCache* cache = immediate::PxCreateArticulationCache(x);   // laid out for 3 dofs
    const bool changed = setJoint(h[1], joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED));
    for (PxU32 i = 0; i < 3; ++i)
        cache->jointPosition[i] = 7.0f;
    const PxU32 errors = gErrors.count;
    immediate::PxCopyInternalStateToArticulationCache(x, *cache, PxArticulationCacheFlag::ePOSITION);
    const PxU32 copyErrors = gErrors.count - errors;
    printf("       copy %u error(s), 7 / 7 / 7 became %.4f / %.4f / %.4f (expected 1 error and the cache unchanged)", copyErrors,
        cache->jointPosition[0], cache->jointPosition[1], cache->jointPosition[2]);
    const bool pass = changed && copyErrors == 1 && cache->jointPosition[0] == 7.0f && cache->jointPosition[1] == 7.0f && cache->jointPosition[2] == 7.0f;
    immediate::PxReleaseArticulationCache(*cache);
    immediate::PxReleaseArticulation(x);
    return verdict(pass, changed);
}

static bool caseS1() { return caseCreatedWithPosition(false); }
static bool caseS1s() { return caseCreatedWithPosition(true); }

int main(int argc, char** argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);   // unbuffered: the lines of earlier cases reach a redirected log even if a later case crashes
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    struct Case
    {
        const char* name;
        bool (*run)();
    };
    static const Case cases[] = { { "S1", caseS1 }, { "S1s", caseS1s }, { "S2", caseSetPositionLater }, { "S3", caseNewAxisTakesGivenPosition },
        { "S4", caseRelockedAxis }, { "T", caseCacheWriteUsesNewJointFrame }, { "U", caseStaleCaches }, { "U2", caseStaleCacheBeforeStep } };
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
