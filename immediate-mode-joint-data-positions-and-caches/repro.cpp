// Reproduction and regression test: PhysX 5.9.0 immediate-mode articulations (commit 517a0073), joint positions, joint velocities and caches.
//
// PxArticulationJointDataRC::jointPos / jointVel are only copied into the joint cores: neither PxEndCreateArticulationRC() nor PxSetJointData()
// puts them into the per-dof arrays the simulation uses, and PxGetJointData() reports the joint cores' values. The cache calls do not apply
// the joint changes PxSetJointData() recorded: a cache is created, read and written with the dof layout and the joint frames from before
// them, and a cache created before a change of the dof layout is used after it without an error. The cases (fixed base, no gravity):
//   S1  a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s
//   S2  a revolute joint about z given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData()
//   S3  a revolute joint moved from x (twist) to z (swing2) with a swing2 position of 0.3 rad in the same PxSetJointData() call
//   T   a joint frame turned 90 degrees about y through PxSetJointData(), then a position written through PxApplyArticulationCache()
//   U   a cache created before a joint change that altered the dof layout (3 -> 1 dofs, then 1 -> 3), used after it
// Every case first reads back its own setup: a case whose setup did not take prints SETUP-INVALID instead of PASS or FAIL.
// Arguments: the names of the cases to run (default: all). Exit code: the number of failed cases.
// "<program> --csv A <file>" / "--csv B <file>" writes the link pose at every step instead, for the animation (see recordA / recordB).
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

static PxDefaultAllocator gAllocator;
struct CountingErrorCallback : PxErrorCallback
{
    PxU32 count = 0;
    bool print = true;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        if (print)
            printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static CountingErrorCallback gErrors;

static const PxArticulationMotion::Enum FREE = PxArticulationMotion::eFREE;
static const PxArticulationMotion::Enum LOCKED = PxArticulationMotion::eLOCKED;
static const PxVec3 Z_AXIS(0.0f, 0.0f, 1.0f);

static const char* verdict(bool pass, bool setup)
{
    return pass ? "PASS" : (setup ? "FAIL" : "SETUP-INVALID");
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

static bool caseCreatedWithPosition()   // S1
{
    const Joint swing2 = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(swing2, 0.5f, 0.7f, h);
    if (!x)
    {
        printf("[SETUP-INVALID] S1 creation failed\n");
        return false;
    }
    const PxReal placed = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal velocity = readDof(x, PxArticulationCacheFlag::eVELOCITY, 0);
    step(x);
    const PxReal stepped = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    PxArticulationJointDataRC d;
    const bool got = immediate::PxGetJointData(h[1], d);
    const PxReal reported = d.jointPos[PxArticulationAxis::eSWING2];
    immediate::PxReleaseArticulation(x);

    const bool setup = got && PxAbs(placed - 0.5f) < 1e-5f;
    const bool pass = setup && PxAbs(position - 0.5f) < 1e-6f && PxAbs(velocity - 0.7f) < 1e-6f && stepped > 0.505f && PxAbs(turned - stepped) < 1e-4f &&
        PxAbs(reported - stepped) < 1e-6f;
    printf("[%s] S1 a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s: setup check its link was placed at %.4f rad (expected 0.5); "
        "right after the creation the joint reads %.4f rad and %.4f rad/s (expected 0.5 and 0.7); after one step %.4f rad (expected above 0.505: the 0.7 rad/s moved it), "
        "the link is turned %.4f rad (expected the same) and PxGetJointData reports %.4f rad (expected the same)\n",
        verdict(pass, setup), placed, position, velocity, stepped, turned, reported);
    return pass;
}

static bool caseSetPositionLater()   // S2
{
    const Joint swing2 = joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(swing2, 0.0f, 0.0f, h);
    if (!x)
    {
        printf("[SETUP-INVALID] S2 creation failed\n");
        return false;
    }
    step(x);
    PxArticulationJointDataRC d;
    bool set = immediate::PxGetJointData(h[1], d);
    d.jointPos[PxArticulationAxis::eSWING2] = 0.3f;
    d.jointVel[PxArticulationAxis::eSWING2] = -0.4f;
    set = set && immediate::PxSetJointData(h[1], d);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal velocity = readDof(x, PxArticulationCacheFlag::eVELOCITY, 0);
    step(x);
    const PxReal stepped = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    const bool got = immediate::PxGetJointData(h[1], d);
    const PxReal reported = d.jointPos[PxArticulationAxis::eSWING2];
    immediate::PxReleaseArticulation(x);

    const bool setup = set && got;
    const bool pass = setup && PxAbs(position - 0.3f) < 1e-6f && PxAbs(velocity + 0.4f) < 1e-6f && stepped < 0.295f && stepped > 0.28f && PxAbs(turned - stepped) < 1e-4f &&
        PxAbs(reported - stepped) < 1e-6f;
    printf("[%s] S2 a revolute joint about z at 0 rad given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData: setup check PxGetJointData and "
        "PxSetJointData accepted %d %d; right after the call the joint reads %.4f rad and %.4f rad/s (expected 0.3 and -0.4); after one step %.4f rad (expected between "
        "0.28 and 0.295), the link is turned %.4f rad (expected the same) and PxGetJointData reports %.4f rad (expected the same)\n",
        verdict(pass, setup), int(set), int(got), position, velocity, stepped, turned, reported);
    return pass;
}

static bool caseNewAxisTakesGivenPosition()   // S3
{
    const Joint twist = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(twist, 0.0f, 0.0f, h);
    if (!x)
    {
        printf("[SETUP-INVALID] S3 creation failed\n");
        return false;
    }
    step(x);
    PxArticulationJointDataRC d;
    bool set = immediate::PxGetJointData(h[1], d);
    d.motion[PxArticulationAxis::eTWIST] = LOCKED;
    d.motion[PxArticulationAxis::eSWING2] = FREE;
    d.jointPos[PxArticulationAxis::eSWING2] = 0.3f;
    set = set && immediate::PxSetJointData(h[1], d);
    step(x);
    const PxReal position = readDof(x, PxArticulationCacheFlag::ePOSITION, 0);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, Z_AXIS);
    immediate::PxReleaseArticulation(x);

    const bool setup = set;
    const bool pass = setup && PxAbs(position - 0.3f) < 1e-5f && PxAbs(turned - 0.3f) < 1e-4f;
    printf("[%s] S3 a revolute joint moved from twist to swing2 with a swing2 position of 0.3 rad in the same PxSetJointData call: setup check PxGetJointData and "
        "PxSetJointData accepted %d; after one step swing2 reads %.4f rad and the link is turned %.4f rad about z (expected 0.3 and 0.3)\n",
        verdict(pass, setup), int(set), position, turned);
    return pass;
}

static bool caseCacheWriteUsesNewJointFrame()   // T
{
    const Joint twist = joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(twist, 0.0f, 0.0f, h);
    if (!x)
    {
        printf("[SETUP-INVALID] T creation failed\n");
        return false;
    }
    const PxVec3 yAxis(0.0f, 1.0f, 0.0f);
    step(x);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 0, 0.0f);   // a first cache write
    const PxReal before = rotationAbout(linkPose(h[1]).q, yAxis);
    // the child frame turned 90 degrees about y, then the position written again through the cache, which places the link from the joint frames
    PxArticulationJointDataRC d;
    bool set = immediate::PxGetJointData(h[1], d);
    d.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f), PxQuat(PxHalfPi, yAxis));
    set = set && immediate::PxSetJointData(h[1], d);
    writeDof(x, PxArticulationCacheFlag::ePOSITION, 0, 0.0f);
    const PxReal turned = rotationAbout(linkPose(h[1]).q, yAxis);
    immediate::PxReleaseArticulation(x);

    const bool setup = set && PxAbs(before) < 1e-5f;
    const bool pass = setup && PxAbs(PxAbs(turned) - PxHalfPi) < 1e-4f;
    printf("[%s] T a joint frame turned 90 degrees about y through PxSetJointData, then a position written through PxApplyArticulationCache: setup check the link was "
        "turned %.6f rad about y before (expected 0), PxGetJointData and PxSetJointData accepted %d; right after the cache write the link is turned %.4f rad about y "
        "(expected 1.5708 either sign: placed with the new frame)\n",
        verdict(pass, setup), before, int(set), turned);
    return pass;
}

static bool caseStaleCacheRefused()   // U
{
    const Joint spherical = joint(PxArticulationJointType::eSPHERICAL, FREE, FREE, FREE);
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(spherical, 0.0f, 0.0f, h);
    if (!x)
    {
        printf("[SETUP-INVALID] U creation failed\n");
        return false;
    }
    step(x);
    PxArticulationCache* large = immediate::PxCreateArticulationCache(x);   // laid out for 3 dofs
    // both swings locked (3 -> 1 dofs): the cache is larger than the new layout, so a library without a check stays inside it here
    const bool shrunk = setJoint(h[1], joint(PxArticulationJointType::eREVOLUTE, FREE, LOCKED, LOCKED));
    const PxQuat poseBefore = linkPose(h[1]).q;
    for (PxU32 i = 0; i < 3; ++i)
        large->jointPosition[i] = 7.0f;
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
    const bool shrinkRefused = copyErrors == 1 && applyErrors == 1 && copied[0] == 7.0f && copied[1] == 7.0f && copied[2] == 7.0f && turned < 1e-6f;
    // both swings freed again (1 -> 3 dofs), only where the first change was refused: without a check, a cache laid out for 1 dof would be
    // written past its end
    bool grown = false;
    PxU32 growErrors = 0;
    PxReal growCopied = 0.0f;
    char growText[200];
    if (shrinkRefused)
    {
        PxArticulationCache* small = immediate::PxCreateArticulationCache(x);   // laid out for 1 dof
        grown = setJoint(h[1], spherical);
        small->jointPosition[0] = 7.0f;
        errors = gErrors.count;
        immediate::PxCopyInternalStateToArticulationCache(x, *small, PxArticulationCacheFlag::ePOSITION);
        growErrors = gErrors.count - errors;
        growCopied = small->jointPosition[0];
        immediate::PxReleaseArticulationCache(*small);
        snprintf(growText, sizeof(growText), "the copy raised %u error(s) and left the cache at %.4f (expected 1 and 7)", growErrors, growCopied);
    }
    else
    {
        snprintf(growText, sizeof(growText), "not run (the first cache was not refused, and a cache laid out for 1 dof would be written past its end)");
    }
    // a cache created after the changes is accepted
    PxArticulationCache* fresh = immediate::PxCreateArticulationCache(x);
    errors = gErrors.count;
    immediate::PxCopyInternalStateToArticulationCache(x, *fresh, PxArticulationCacheFlag::ePOSITION);
    const PxU32 freshErrors = gErrors.count - errors;
    immediate::PxReleaseArticulationCache(*fresh);
    immediate::PxReleaseArticulationCache(*large);
    immediate::PxReleaseArticulation(x);

    const bool setup = shrunk && (!shrinkRefused || grown);
    const bool pass = setup && shrinkRefused && growErrors == 1 && growCopied == 7.0f && freshErrors == 0;
    printf("[%s] U a cache created before a joint change that altered the dof layout: setup check PxSetJointData accepted %d %d; after 3 -> 1 dofs "
        "PxCopyInternalStateToArticulationCache raised %u error(s) and left the cache at %.4f / %.4f / %.4f (expected 1 and 7 / 7 / 7), PxApplyArticulationCache raised "
        "%u error(s) and turned the link %.6f rad (expected 1 and 0); after 1 -> 3 dofs %s; a cache created after the changes copies with %u error(s) (expected 0)\n",
        verdict(pass, setup), int(shrunk), int(grown), copyErrors, copied[0], copied[1], copied[2], applyErrors, turned, growText, freshErrors);
    return pass;
}

// For the animation: the link pose (position and half axis in the xy plane) and the joint position and velocity, at every step.
static void writeRow(FILE* f, int s, PxArticulationHandle x, const PxArticulationLinkHandle* h)
{
    const PxTransform pose = linkPose(h[1]);
    const PxVec3 a = pose.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
    fprintf(f, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, pose.p.x, pose.p.y, a.x, a.y, readDof(x, PxArticulationCacheFlag::ePOSITION, 0),
        readDof(x, PxArticulationCacheFlag::eVELOCITY, 0));
}

// Case S1 over 90 steps (row 0 is right after the creation).
static void recordA(FILE* f)
{
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE), 0.5f, 0.7f, h);
    fprintf(f, "step,x,y,hx,hy,q,v\n");
    writeRow(f, 0, x, h);
    for (int s = 1; s <= 90; ++s)
    {
        step(x);
        writeRow(f, s, x, h);
    }
    immediate::PxReleaseArticulation(x);
}

// A joint at rest at 0 rad; before step 31, PxSetJointData() gives it a position of 1 rad and a velocity of -0.5 rad/s. 90 steps.
static void recordB(FILE* f)
{
    PxArticulationLinkHandle h[2];
    const PxArticulationHandle x = createOne(joint(PxArticulationJointType::eREVOLUTE, LOCKED, LOCKED, FREE), 0.0f, 0.0f, h);
    fprintf(f, "step,x,y,hx,hy,q,v\n");
    writeRow(f, 0, x, h);
    for (int s = 1; s <= 90; ++s)
    {
        if (s == 31)
        {
            PxArticulationJointDataRC d;
            immediate::PxGetJointData(h[1], d);
            d.jointPos[PxArticulationAxis::eSWING2] = 1.0f;
            d.jointVel[PxArticulationAxis::eSWING2] = -0.5f;
            immediate::PxSetJointData(h[1], d);
        }
        step(x);
        writeRow(f, s, x, h);
    }
    immediate::PxReleaseArticulation(x);
}

static bool wanted(int argc, char** argv, const char* name)
{
    if (argc < 2)
        return true;
    for (int i = 1; i < argc; ++i)
    {
        if (!strcmp(argv[i], name))
            return true;
    }
    return false;
}

int main(int argc, char** argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);   // unbuffered: the lines of earlier cases reach a redirected log even if a later case crashes
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale(), false, NULL);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        gErrors.print = false;
        if (!strcmp(argv[2], "A"))
            recordA(f);
        else if (!strcmp(argv[2], "B"))
            recordB(f);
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
        { "S1", caseCreatedWithPosition },
        { "S2", caseSetPositionLater },
        { "S3", caseNewAxisTakesGivenPosition },
        { "T", caseCacheWriteUsesNewJointFrame },
        { "U", caseStaleCacheRefused },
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
