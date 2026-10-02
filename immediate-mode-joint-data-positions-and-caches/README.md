# Immediate mode ignores joint positions and velocities

## Summary

In immediate mode, the joint positions and velocities in the joint data are stored, but never used.

A joint created at 0.5 rad and 0.7 rad/s starts at 0 rad and 0 rad/s. Values given later through `PxSetJointData()` are ignored too. `PxGetJointData()` still reports them, which hides the problem.

The cache functions have two more problems. They ignore joint changes that are still pending, so a position written through a cache uses the old joint frames.

And a cache made before the joint layout changed is still accepted. If the new layout has more dofs, the copy writes past the end of the cache.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

A revolute joint about z, no gravity:

- Row 1: the joint is created at 0.5 rad and 0.7 rad/s.
  - Left (PhysX 5.9.0): at the first step, the link snaps to 0 rad and stays there.
  - Right (with the fix): it starts at 0.5 rad and turns.
- Row 2: right after creation, `PxSetJointData()` gives the resting joint a speed of 0.7 rad/s.
  - Left: nothing happens.
  - Right: the joint turns.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

The fix builds on the one in [immediate-mode-set-joint-data-dof-layout-change](../immediate-mode-set-joint-data-dof-layout-change/). The problems here do not depend on it.

## Cause

Line numbers are at `517a0073`.

- `initJointCore()` and `PxSetJointData()` copy positions and velocities into the joint data only (`physx/source/immediatemode/src/NpImmediateMode.cpp:904-905`, `1338-1339`). Nothing loads them into the simulation, which starts at 0 rad and 0 rad/s.
- A scene does load them, when an articulation is added (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:270-277`).
- Pending joint changes are applied only when the next step starts (1127-1131), not by the cache functions (1087-1106).
- `PxArticulationCache::version` exists to catch a stale cache. The scene checks it in debug and checked builds (`physx/source/physx/src/NpArticulationReducedCoordinate.cpp:156`, `194`). Immediate mode never sets or checks it.

## Fix

A suggestion (1 file, +88 / -32 lines), on top of the fix for joint layout changes:

- Positions, velocities and drive targets are loaded from the joint data when an articulation is created. `PxSetJointData()` writes them at once, and `PxGetJointData()` reports the current values.
- The cache functions apply pending joint changes first.
- A cache remembers the layout it was made for. Copy and apply refuse a cache from another layout with an error, in every build.

Effects on existing code:

- After a layout change, caches must be created again.
- With a joint change pending, the cache functions now apply it, so they are not read-only. Do not call them between `PxComputeUnconstrainedVelocities()` and `PxUpdateArticulationBodies()`.
- `PxSetJointData()` now also sets the joint's position and velocity from the struct. Pass a struct just read with `PxGetJointData()`, not an old copy.
- An axis that loses its dof starts at 0 rad and 0 rad/s when it is unlocked again.
- For a spherical joint, a given position does not move the link, as in a scene. A cache write with `ePOSITION` does.

```diff
diff --git a/physx/source/immediatemode/src/NpImmediateMode.cpp b/physx/source/immediatemode/src/NpImmediateMode.cpp
index 165ce3539..d496a066e 100644
--- a/physx/source/immediatemode/src/NpImmediateMode.cpp
+++ b/physx/source/immediatemode/src/NpImmediateMode.cpp
@@ -161,6 +161,8 @@ namespace
 
 						bool							mImmDirty;
 						bool							mJCalcDirty;
+						// counts the changes of the dof layout; a cache records it when it is created (PxArticulationCache::version)
+						PxU32							mLayoutVersion;
 		private:
 						void							initJointCore(Dy::ArticulationJointCore& core, const PxArticulationJointDataRC& inboundJoint);
 	};
@@ -869,7 +871,8 @@ bool immediate::PxGenerateContacts(	const PxGeometry* const * geom0, const PxGeo
 immArticulation::immArticulation(const PxArticulationDataRC& data) :
 	mFlags		(data.flags),
 	mImmDirty	(true),
-	mJCalcDirty	(true)
+	mJCalcDirty	(true),
+	mLayoutVersion	(0)
 {
 	initData(NULL, &mFlags);
 }
@@ -981,11 +984,14 @@ PxU32 immArticulation::addLink(const PxU32 parentIndex, const PxArticulationLink
 	return index;
 }
 
-// Loads the drive targets of every dof from the joint cores into the low-level arrays, as Sc::ArticulationSim::initializeConfiguration()
-// does for an articulation added to a scene. The joint cores hold every target: PxSetJointData() and PxApplyArticulationCache() write them.
-static void loadDriveTargetsFromCores(ArticulationData& data)
+// Loads the positions, velocities and drive targets of every dof from the joint cores into the low-level arrays, as
+// Sc::ArticulationSim::initializeConfiguration() does for an articulation added to a scene. PxSetJointData() writes all of them into the
+// joint cores, and PxApplyArticulationCache() the drive targets.
+static void loadJointStateFromCores(ArticulationData& data)
 {
 	const ArticulationLink* links = data.getLinks();
+	PxReal* positions = data.getJointPositions();
+	PxReal* velocities = data.getJointVelocities();
 	PxReal* targetPositions = data.getJointTargetPositions();
 	PxReal* targetVelocities = data.getJointTargetVelocities();
 	const PxU32 linkCount = data.getLinkCount();
@@ -995,9 +1001,12 @@ static void loadDriveTargetsFromCores(ArticulationData& data)
 		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
 		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
 		{
+			const PxU32 dof = jointDatum.jointOffset + i;
 			const PxU8 axis = joint->dofIds[i];
-			targetPositions[jointDatum.jointOffset + i] = joint->targetP[axis];
-			targetVelocities[jointDatum.jointOffset + i] = joint->targetV[axis];
+			positions[dof] = joint->jointPos[axis];
+			velocities[dof] = joint->jointVel[axis];
+			targetPositions[dof] = joint->targetP[axis];
+			targetVelocities[dof] = joint->targetV[axis];
 		}
 	}
 }
@@ -1020,12 +1029,15 @@ static bool jointAxesChanged(const ArticulationJointCore& joint, const Articulat
 
 // Applies the joint changes recorded by PxSetJointData(). When the unlocked axes of a joint changed, its dofs are laid out again, the dof
 // offsets of the joints after it in link order move if its dof count changed, and setupDofs() reallocates the per-dof arrays if the dof
-// total changed. Positions, velocities and forces are then carried across by (link, axis); an axis that gets a dof starts at 0, as every
-// axis does when immediate mode creates an articulation. The drive targets are loaded from the joint cores, as a scene does when it adds an
-// articulation (Sc::ArticulationSim::initializeConfiguration()). A scene then places every link from the joint positions (updateKinematic()).
-// Here only the link of a joint whose axes changed is placed that way, which drops its rotation about an axis that got locked and, for a
-// spherical joint, a rotation it held about an axis that got unlocked; the descendants of that link move with it. Every other link keeps its
-// pose relative to its parent: a spherical joint's link can hold a rotation its joint positions do not.
+// total changed. As a scene does when it adds an articulation, the state of every dof is then loaded from the joint cores, except that
+// the positions, velocities and forces of the axes that keep their dof are carried across by (link, axis): an axis that gets a dof starts
+// from its joint core's position and velocity, which PxSetJointData() sets, and with no force, and an axis that loses its dof is at 0 from
+// then on, also in its joint core (unlike a scene's remove and add, which would bring its last state back: its link has lost that rotation,
+// so the old value would make the joint jump). A scene then places every link from the joint positions (updateKinematic()). Here only the
+// link of a joint whose axes changed is placed that way, which drops its rotation about an axis that got locked and, for a spherical joint,
+// a rotation it held about an axis that got unlocked; the descendants of that link move with it. Every other link keeps its pose relative
+// to its parent: a spherical joint's link can hold a rotation its joint positions do not.
+// Caches created before are refused from then on (mLayoutVersion).
 void immArticulation::applyJointDataChanges()
 {
 	ArticulationData& data = mArticulationData;
@@ -1062,6 +1074,7 @@ void immArticulation::applyJointDataChanges()
 	}
 
 	data.setupDofs();
+	loadJointStateFromCores(data);
 
 	PxReal* positions = data.getJointPositions();
 	PxReal* velocities = data.getJointVelocities();
@@ -1074,13 +1087,20 @@ void immArticulation::applyJointDataChanges()
 		{
 			const PxU32 dof = jointDatum.jointOffset + i;
 			const PxU32 from = oldDof[linkID * PxArticulationAxis::eCOUNT + joint->dofIds[i]];
-			positions[dof] = from != 0xffffffff ? old[from] : 0.0f;
-			velocities[dof] = from != 0xffffffff ? old[oldDofs + from] : 0.0f;
+			if(from != 0xffffffff)
+			{
+				positions[dof] = old[from];
+				velocities[dof] = old[oldDofs + from];
+			}
 			forces[dof] = from != 0xffffffff ? old[2 * oldDofs + from] : 0.0f;
 		}
+		for(PxU32 axis = 0; axis < PxArticulationAxis::eCOUNT; ++axis)
+		{
+			if(oldDof[linkID * PxArticulationAxis::eCOUNT + axis] != 0xffffffff && joint->motion[axis] == PxArticulationMotion::eLOCKED)
+				joint->jointPos[axis] = joint->jointVel[axis] = 0.0f;
+		}
 		joint->jCalcUpdateFrames = true;	// the motion matrices are stored at the dof offsets
 	}
-	loadDriveTargetsFromCores(data);
 	jcalc<true>(data);
 
 	PxArray<PxTransform> before(linkCount);
@@ -1101,6 +1121,7 @@ void immArticulation::applyJointDataChanges()
 		moved[linkID] = axesChanged[linkID] || moved[parent];
 		links[linkID].bodyCore->body2World = moved[linkID] ? links[parent].bodyCore->body2World * relative[linkID] : before[linkID];
 	}
+	mLayoutVersion++;
 }
 
 void immArticulation::complete()
@@ -1113,7 +1134,7 @@ void immArticulation::complete()
 
 	const PxU32 linkSize = mLinks.size();
 	setupLinks(linkSize, const_cast<ArticulationLink*>(mLinks.begin()));
-	loadDriveTargetsFromCores(mArticulationData);
+	loadJointStateFromCores(mArticulationData);
 	jcalc<true>(mArticulationData);
 	mJCalcDirty = false;
 	initPathToRoot();
@@ -1209,17 +1230,39 @@ void immediate::PxReleaseArticulation(PxArticulationHandle articulation)
 	PxAlignedAllocator<64>().deallocate(articulation);
 }
 
+// Applies the joint changes PxSetJointData() recorded, as the unconstrained-velocity computation does: a cache is created, read and
+// written in the dof layout and with the joint frames these changes give, as FeatherstoneArticulation::applyCache() updates the joint
+// frames before it places the links.
+static void applyPendingJointChanges(immArticulation* immArt)
+{
+	immArt->complete();
+	if(immArt->mJCalcDirty)
+	{
+		immArt->mJCalcDirty = false;
+		immArt->applyJointDataChanges();
+	}
+}
+
 PxArticulationCache* immediate::PxCreateArticulationCache(PxArticulationHandle articulation)
 {
 	immArticulation* immArt = static_cast<immArticulation*>(articulation);
-	immArt->complete();
+	applyPendingJointChanges(immArt);
 
-	return FeatherstoneArticulation::createCache(immArt->getDofs(), immArt->getBodyCount());
+	PxArticulationCache* cache = FeatherstoneArticulation::createCache(immArt->getDofs(), immArt->getBodyCount());
+	if(cache)
+		cache->version = immArt->mLayoutVersion;	// a cache is laid out for the dofs of this layout
+	return cache;
 }
 
 void immediate::PxCopyInternalStateToArticulationCache(PxArticulationHandle articulation, PxArticulationCache& cache, PxArticulationCacheFlags flag)
 {
 	immArticulation* immArt = static_cast<immArticulation *>(articulation);
+	applyPendingJointChanges(immArt);
+	if(cache.version != immArt->mLayoutVersion)
+	{
+		PxGetFoundation().error(PxErrorCode::eINVALID_PARAMETER, PX_FL, "PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.");
+		return;
+	}
 	immArt->copyInternalStateToCache(cache, flag, false);	
 }
 
@@ -1227,6 +1270,12 @@ void immediate::PxApplyArticulationCache(PxArticulationHandle articulation, PxAr
 {
 	bool shouldWake = false;
 	immArticulation* immArt = static_cast<immArticulation *>(articulation);
+	applyPendingJointChanges(immArt);
+	if(cache.version != immArt->mLayoutVersion)
+	{
+		PxGetFoundation().error(PxErrorCode::eINVALID_PARAMETER, PX_FL, "PxApplyArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.");
+		return;
+	}
 	immArt->applyCache(cache, flag, shouldWake);
 
 	// Drive targets written through the cache go into the joint cores too, as PxSetJointData() writes them: PxGetJointData() returns them,
@@ -1269,12 +1318,7 @@ void immediate::PxComputeUnconstrainedVelocities(PxArticulationHandle articulati
 		return;
 
 	immArticulation* immArt = static_cast<immArticulation*>(articulation);
-	immArt->complete();
-	if(immArt->mJCalcDirty)
-	{
-		immArt->mJCalcDirty = false;
-		immArt->applyJointDataChanges();
-	}
+	applyPendingJointChanges(immArt);
 	immArt->immComputeUnconstrainedVelocitiesPGS(dt, gravity, invLengthScale);
 }
 
@@ -1295,12 +1339,7 @@ void immediate::PxComputeUnconstrainedVelocitiesTGS(PxArticulationHandle articul
 		return;
 
 	immArticulation* immArt = static_cast<immArticulation*>(articulation);
-	immArt->complete();
-	if(immArt->mJCalcDirty)
-	{
-		immArt->mJCalcDirty = false;
-		immArt->applyJointDataChanges();
-	}
+	applyPendingJointChanges(immArt);
 	immArt->immComputeUnconstrainedVelocitiesTGS(dt, totalDt, invDt, invTotalDt, gravity, invLengthScale);
 }
 
@@ -1405,6 +1444,19 @@ bool immediate::PxSetMutableLinkData(const PxArticulationLinkHandle& link , cons
 	return true;
 }
 
+// The value of one joint axis in a per-dof array, in the dof layout the arrays follow now, or the joint core's value for an axis without
+// a dof there. The dof is looked up through dofIds, as in writeJointAxisValue() below.
+static PxReal readJointAxisValue(const ArticulationData& data, PxU32 linkIndex, const Dy::ArticulationJointCore& core, PxU32 axis, const PxReal* perDof, PxReal coreValue)
+{
+	const ArticulationJointCoreData& jointDatum = data.getJointData(linkIndex);
+	for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+	{
+		if(core.dofIds[i] == axis)
+			return perDof[jointDatum.jointOffset + i];
+	}
+	return coreValue;
+}
+
 bool immediate::PxGetJointData(const PxArticulationLinkHandle& link, PxArticulationJointDataRC& data)
 {
 	PxU32 index;
@@ -1426,8 +1478,8 @@ bool immediate::PxGetJointData(const PxArticulationLinkHandle& link, PxArticulat
 		data.targetPos[i]	= core.targetP[i];
 		data.targetVel[i]	= core.targetV[i];
 		data.armature[i]	= core.armature[i];
-		data.jointPos[i]	= core.jointPos[i];
-		data.jointVel[i]	= core.jointVel[i];
+		data.jointPos[i]	= readJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointPositions(), core.jointPos[i]);
+		data.jointVel[i]	= readJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointVelocities(), core.jointVel[i]);
 		data.maxJointVelocity[i] = core.maxJointVelocity[i];
 	}
 	return true;
@@ -1496,8 +1548,12 @@ bool immediate::PxSetJointData(const PxArticulationLinkHandle& link, const PxArt
 		core.drives[i]	= data.drives[i];
 		core.maxJointVelocity[i] = data.maxJointVelocity[i];
 
+		// Joint positions and velocities go into the low-level arrays at once, as Sc::ArticulationJointCore::setJointPosition() /
+		// setJointVelocity() do for a scene; an axis without a dof keeps the values in the joint core and starts from them when it gets one.
 		core.jointPos[i] = data.jointPos[i];
 		core.jointVel[i] = data.jointVel[i];
+		writeJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointPositions(), data.jointPos[i]);
+		writeJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointVelocities(), data.jointVel[i]);
 
 		// PT: joint motion read by jcalc in computeJointDof. 
 		if(core.motion[i]!=data.motion[i])
```

## Reproduction

The program prints each case with PASS or FAIL. The exit code is the number of failed cases.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| S1: a revolute joint created at 0.5 rad and 0.7 rad/s | it reads 0 rad and 0 rad/s; the link snaps to 0 rad | 0.5 rad and 0.7 rad/s |
| S1s: the same with a spherical joint | it reads 0 rad and 0 rad/s; after a step the angle comes back from the link, but not the speed | 0.5 rad and 0.7 rad/s |
| S2: 0.3 rad and -0.4 rad/s given later | ignored | taken |
| S3: an axis change, with a position for the new axis | ignored | taken |
| S4: an axis locked for one step, then unlocked | it starts at 0 rad/s | the same |
| T: a position written through a cache after a frame change | old frame used | new frame used |
| U, U2: a cache made before a layout change | no error; the cache is overwritten | an error; the cache stays as it was |

Case U uses memory that nothing initialized, so its output changes from run to run.

In 100 runs it gave 7 different outputs (6 on `main`), always failing. With the fix, every run gave the same output.

Output with PhysX 5.9.0 (one run):

```
S1   a revolute joint created at 0.5 rad and 0.7 rad/s about z (its link placed at 0.5000 rad)
       right after: 0.0000 rad, 0.0000 rad/s (expected 0.5, 0.7)
       one step later: joint 0.0000 rad, link 0.0000 rad, PxGetJointData() 0.5000 rad (expected above 0.505, all equal)  => FAIL
S1s  a spherical joint created at 0.5 rad and 0.7 rad/s about z (its link placed at 0.5000 rad)
       right after: 0.0000 rad, 0.0000 rad/s (expected 0.5, 0.7)
       one step later: joint 0.5000 rad, link 0.5000 rad, PxGetJointData() 0.5000 rad (expected above 0.505, all equal)  => FAIL
S2   a revolute joint at rest, given 0.3 rad and -0.4 rad/s about z through PxSetJointData()
       right after: 0.0000 rad, 0.0000 rad/s (expected 0.3, -0.4)
       one step later: joint 0.0000 rad, link 0.0000 rad, PxGetJointData() 0.3000 rad (expected 0.28 to 0.295, all equal)  => FAIL
S3   a revolute joint moved from x to z, given 0.3 rad on z in the same PxSetJointData() call
       one step later: joint 0.0000 rad, link 0.0000 rad about z (expected 0.3, 0.3)  => FAIL
S4   a spherical joint turning about swing1 at 1.9970 rad/s; swing1 locked for one step, then unlocked
       one step later swing1 turns at 0.0000 rad/s (expected 0: nothing turned it while it was locked)  => PASS
T    the child frame turned 90 degrees about y through PxSetJointData() (the link at 0.0000 rad), then a position written through a cache
       the link is turned 0.0000 rad about y (expected -1.5708: placed with the new frame)  => FAIL
U    caches created before a joint change that altered the dof layout, used one step later
       3 -> 1 dofs: copy 0 error(s), 7 / 7 / 7 became 0.0000 / 7.0000 / 7.0000; apply 0 error(s), the link turned 0.0000 rad
       1 -> 3 dofs: copy 0 error(s), 7 / 7 / 7 (position, force, target of dof 0) became -0.0000 / -0.0000 / -0.0000
       a new cache: copy 0 error(s) (expected 1 error for each stale cache, which then stays as it was, and 0 here)  => FAIL
U2   a cache created before such a change (3 -> 1 dofs), used right after the PxSetJointData() call
       copy 0 error(s), 7 / 7 / 7 became -0.0000 / -0.0000 / -0.0000 (expected 1 error and the cache unchanged)  => FAIL
1/8 cases passed
```

Output with the fix:

```
S1   a revolute joint created at 0.5 rad and 0.7 rad/s about z (its link placed at 0.5000 rad)
       right after: 0.5000 rad, 0.7000 rad/s (expected 0.5, 0.7)
       one step later: joint 0.5117 rad, link 0.5117 rad, PxGetJointData() 0.5117 rad (expected above 0.505, all equal)  => PASS
S1s  a spherical joint created at 0.5 rad and 0.7 rad/s about z (its link placed at 0.5000 rad)
       right after: 0.5000 rad, 0.7000 rad/s (expected 0.5, 0.7)
       one step later: joint 0.5117 rad, link 0.5117 rad, PxGetJointData() 0.5117 rad (expected above 0.505, all equal)  => PASS
S2   a revolute joint at rest, given 0.3 rad and -0.4 rad/s about z through PxSetJointData()
       right after: 0.3000 rad, -0.4000 rad/s (expected 0.3, -0.4)
       one step later: joint 0.2933 rad, link 0.2933 rad, PxGetJointData() 0.2933 rad (expected 0.28 to 0.295, all equal)  => PASS
S3   a revolute joint moved from x to z, given 0.3 rad on z in the same PxSetJointData() call
       one step later: joint 0.3000 rad, link 0.3000 rad about z (expected 0.3, 0.3)  => PASS
S4   a spherical joint turning about swing1 at 1.9970 rad/s; swing1 locked for one step, then unlocked
       one step later swing1 turns at 0.0000 rad/s (expected 0: nothing turned it while it was locked)  => PASS
T    the child frame turned 90 degrees about y through PxSetJointData() (the link at 0.0000 rad), then a position written through a cache
       the link is turned -1.5708 rad about y (expected -1.5708: placed with the new frame)  => PASS
U    caches created before a joint change that altered the dof layout, used one step later
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  PhysX error 4: PxApplyArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
       3 -> 1 dofs: copy 1 error(s), 7 / 7 / 7 became 7.0000 / 7.0000 / 7.0000; apply 1 error(s), the link turned 0.0000 rad
       1 -> 3 dofs: copy 1 error(s), 7 / 7 / 7 (position, force, target of dof 0) became 7.0000 / 7.0000 / 7.0000
       a new cache: copy 0 error(s) (expected 1 error for each stale cache, which then stays as it was, and 0 here)  => PASS
U2   a cache created before such a change (3 -> 1 dofs), used right after the PxSetJointData() call
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
       copy 1 error(s), 7 / 7 / 7 became 7.0000 / 7.0000 / 7.0000 (expected 1 error and the cache unchanged)  => PASS
8/8 cases passed
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name.

<details>
<summary>Source</summary>

```cpp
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
```

</details>

## Notes

- With both fixes, the program of the layout-change report passes all its cases, with exactly the same output.
- We build and test the CPU library only.
