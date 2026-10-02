# Immediate-mode articulations: joint positions and velocities given in the joint data never reach the simulation, and the cache calls ignore pending joint changes

## Summary

`PxArticulationJointDataRC` has `jointPos[]` and `jointVel[]`. `PxEndCreateArticulationRC()` and `PxSetJointData()` copy them into the joint cores, and nothing else happens with them: the simulation uses the per-dof arrays, and in immediate mode nothing loads the joint cores' positions and velocities into those. (A scene does, in `Sc::ArticulationSim::initializeConfiguration()`.) So:

- a joint created with a position or a velocity starts at 0 rad and 0 rad/s, and its link is moved to the 0 position at the first step;
- a position or a velocity given later through `PxSetJointData()` is ignored;
- `PxGetJointData()` reports the value that was given, not the joint's.

The cache calls also miss changes. `PxCreateArticulationCache()`, `PxCopyInternalStateToArticulationCache()` and `PxApplyArticulationCache()` do not apply the joint changes that `PxSetJointData()` recorded; only `PxComputeUnconstrainedVelocities()` and its TGS version do. A cache is therefore created with the dof count from before those changes, and a position written through a cache places the links with the joint frames from before them. Finally, a cache created before a change of the dof layout is accepted after it without an error, and a cache with fewer dofs than the new layout is written past its end. `PxArticulationCache::version` exists for this check, and the scene path uses it, but immediate mode neither sets it nor checks it.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows two cases of the reproduction program below, drawn from the link pose recorded at every step (step 0: right after the creation). Fixed base, no gravity; a revolute joint about z and a link 1 m long.

- Row 1 (case S1): the joint is created with a position of 0.5 rad and a velocity of 0.7 rad/s, and its link is placed at 0.5 rad. Left (PhysX 5.9.0): the joint reads 0 rad and 0 rad/s; at the first step the link snaps to 0 rad and never moves. Right (with the fix): the joint starts at 0.5 rad and turns at 0.7 rad/s.
- Row 2: the joint is at rest at 0 rad. Before step 31, `PxSetJointData()` gives it a position of 1 rad and a velocity of -0.5 rad/s. Left: nothing happens. Right: from step 31 the joint is at 1 rad and turns back at 0.5 rad/s.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

The suggested fix builds on the one in the report about `PxSetJointData()` changes to the free axes of a joint ([immediate-mode-set-joint-data-dof-layout-change](../immediate-mode-set-joint-data-dof-layout-change/)), because it carries the positions and velocities across a change of the dof layout too. The problems here do not depend on that one: with only that fix, the program below prints the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

- `immArticulation::initJointCore()` (`physx/source/immediatemode/src/NpImmediateMode.cpp:904-905`) and `immediate::PxSetJointData()` (same file, 1338-1339) copy the positions and velocities into the joint core only:

  ```cpp
  core.jointPos[i] = data.jointPos[i];
  core.jointVel[i] = data.jointVel[i];
  ```

  `immArticulation::complete()` (982-997) lays the dofs out but does not load the positions and velocities into the per-dof arrays, which `resizeJointData()` has zeroed. `PxGetJointData()` reports `core.jointPos` / `core.jointVel` (1283-1284).
- In a scene, `Sc::ArticulationSim::initializeConfiguration()` loads them when the articulation is added (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:270-277`), and `Sc::ArticulationJointCore::setJointPosition()` / `setJointVelocity()` write the joint core and the per-dof array at once (`physx/source/simulationcontroller/src/ScArticulationJointCore.cpp:158-184` and `210-232`; the comment says this has to happen immediately because the cache API reads the low-level articulation).
- `PxCreateArticulationCache()` (`NpImmediateMode.cpp:1087-1093`) calls `complete()` only, and `PxCopyInternalStateToArticulationCache()` / `PxApplyArticulationCache()` (1095-1106) go straight to `FeatherstoneArticulation::copyInternalStateToCache()` / `applyCache()`. The joint changes `PxSetJointData()` recorded (`mJCalcDirty`) are applied only in `PxComputeUnconstrainedVelocities()` (1127-1131) and the TGS version (1153-1157). `FeatherstoneArticulation::applyCache()` recomputes the joint frames only if its own `mJcalcDirty` is set (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:389-394`), and in immediate mode that flag is set only by the constructor (`DyFeatherstoneArticulation.cpp:224`).
- `PxArticulationCache::version` is documented as "the cache version used internally to check compatibility with the articulation, i.e. detect if the articulation configuration changed after the cache was created" (`physx/include/PxArticulationReducedCoordinate.h:383`). The scene path sets and checks it (`physx/source/physx/src/NpArticulationReducedCoordinate.cpp:130`, `156`, `194`); immediate mode does neither.

## Fix

A suggestion (1 file, +118 / -30 lines), on top of the fix for the dof layout changes:

- `complete()` loads the position and velocity of every dof from the joint cores, as `initializeConfiguration()` does in a scene.
- `PxSetJointData()` writes a changed position or velocity into the per-dof arrays at once, as `setJointPosition()` / `setJointVelocity()` do in a scene. It compares with the current value, so passing back what `PxGetJointData()` returned changes nothing. `PxGetJointData()` reports the current values; an axis without a dof keeps its value in the joint core.
- When the dof layout changes, positions and velocities go through the joint cores, as when a scene removes an articulation and adds it back. An axis that keeps its dof keeps its state, and a newly freed axis starts from the joint core's value: the one the joint data gave, or the axis's last state.
- The three cache calls first apply the joint changes `PxSetJointData()` recorded, with the same code as the unconstrained-velocity computation.
- A counter of dof layout changes goes into `PxArticulationCache::version` when a cache is created. `PxCopyInternalStateToArticulationCache()` and `PxApplyArticulationCache()` refuse a cache from another layout with an error. In a scene this check is a `PX_CHECK_AND_RETURN`, which only builds with `PX_CHECKED` (checked and debug) compile in (`physx/include/foundation/PxErrors.h:83-92`); here it is always on, because any `PxSetJointData()` call can change the layout, and a smaller cache would be written past its end.

```diff
diff --git a/physx/source/immediatemode/src/NpImmediateMode.cpp b/physx/source/immediatemode/src/NpImmediateMode.cpp
index ee6a46d6d..9a289913d 100644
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
@@ -1002,6 +1005,47 @@ static void loadDriveTargetsFromCores(ArticulationData& data)
 	}
 }
 
+// Loads the positions and velocities of every dof from the joint cores into the low-level arrays (what
+// Sc::ArticulationSim::initializeConfiguration() does for an articulation added to a scene).
+static void loadJointPositionsAndVelocitiesFromCores(ArticulationData& data)
+{
+	const ArticulationLink* links = data.getLinks();
+	PxReal* positions = data.getJointPositions();
+	PxReal* velocities = data.getJointVelocities();
+	const PxU32 linkCount = data.getLinkCount();
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		const ArticulationJointCore* joint = links[linkID].inboundJoint;
+		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+		{
+			const PxU8 axis = joint->dofIds[i];
+			positions[jointDatum.jointOffset + i] = joint->jointPos[axis];
+			velocities[jointDatum.jointOffset + i] = joint->jointVel[axis];
+		}
+	}
+}
+
+// Saves the positions and velocities of every dof into the joint cores (what a scene does when an articulation is removed).
+static void saveJointPositionsAndVelocitiesToCores(ArticulationData& data)
+{
+	const ArticulationLink* links = data.getLinks();
+	const PxReal* positions = data.getJointPositions();
+	const PxReal* velocities = data.getJointVelocities();
+	const PxU32 linkCount = data.getLinkCount();
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		ArticulationJointCore* joint = links[linkID].inboundJoint;
+		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+		{
+			const PxU8 axis = joint->dofIds[i];
+			joint->jointPos[axis] = positions[jointDatum.jointOffset + i];
+			joint->jointVel[axis] = velocities[jointDatum.jointOffset + i];
+		}
+	}
+}
+
 // True when the free axes of some joint differ from the axes its dofs are laid out for. dofIds describe the layout the low-level arrays
 // follow until ArticulationData::setupDofs() runs again, and configureJointDofs() lists the free axes in axis order, so equal axis sets
 // mean an equal layout.
@@ -1091,9 +1135,11 @@ namespace
 // Applies the joint changes recorded by PxSetJointData(). Drive targets are already in the low-level arrays (PxSetJointData() writes them
 // at once); what is left is the dof layout and the joint frames. When the free axes of any joint changed, the dof layout of the whole
 // articulation changes: the offsets of the joints behind it move, and ArticulationData::setupDofs() reallocates the arrays when the total
-// changes. The per-dof state of every joint is therefore carried across by (link, axis): positions, velocities, forces and drive targets.
-// A newly freed axis starts from zero and takes its drive targets from the joint data, the accelerations restart from zero, and every
-// joint frame is recomputed, because the motion matrices are stored at the dof offsets.
+// changes. The per-dof state of every joint is therefore carried across. Positions and velocities go through the joint cores, as when a
+// scene removes an articulation and adds it back: an axis that keeps its dof keeps its state, and a newly freed axis starts from the joint
+// core's values (those of the joint data, or its last state). Forces and drive targets are carried by (link, axis): a newly freed axis
+// starts without a force and takes its drive targets from the joint data. The accelerations restart from zero, every joint frame is
+// recomputed, because the motion matrices are stored at the dof offsets, and caches created before are refused (mLayoutVersion).
 void immArticulation::applyJointDataChanges()
 {
 	ArticulationData& data = mArticulationData;
@@ -1102,9 +1148,9 @@ void immArticulation::applyJointDataChanges()
 	JointAxisValues saved;
 	if(layoutChanged)
 	{
-		const PxReal* const perDof[5] = { data.getJointPositions(), data.getJointVelocities(), data.getJointForces(),
-										  data.getJointTargetPositions(), data.getJointTargetVelocities() };
-		saved.save(data, perDof, 5);
+		saveJointPositionsAndVelocitiesToCores(data);
+		const PxReal* const perDof[3] = { data.getJointForces(), data.getJointTargetPositions(), data.getJointTargetVelocities() };
+		saved.save(data, perDof, 3);
 	}
 
 	// counts the dofs, reallocates the arrays when the total changed and lays every joint out again (also when a motion only switched
@@ -1113,12 +1159,12 @@ void immArticulation::applyJointDataChanges()
 
 	if(layoutChanged)
 	{
-		saved.restore(data, 0, data.getJointPositions(), true);
-		saved.restore(data, 1, data.getJointVelocities(), true);
-		saved.restore(data, 2, data.getJointForces(), true);
+		loadJointPositionsAndVelocitiesFromCores(data);
+		saved.restore(data, 0, data.getJointForces(), true);
 		loadDriveTargetsFromCores(data);
-		saved.restore(data, 3, data.getJointTargetPositions(), false);
-		saved.restore(data, 4, data.getJointTargetVelocities(), false);
+		saved.restore(data, 1, data.getJointTargetPositions(), false);
+		saved.restore(data, 2, data.getJointTargetVelocities(), false);
+		mLayoutVersion++;
 
 		PxMemZero(data.getJointAccelerations(), sizeof(PxReal) * data.getDofs());
 		const PxU32 linkCount = data.getLinkCount();
@@ -1141,6 +1187,7 @@ void immArticulation::complete()
 	const PxU32 linkSize = mLinks.size();
 	setupLinks(linkSize, const_cast<ArticulationLink*>(mLinks.begin()));
 	loadDriveTargetsFromCores(mArticulationData);
+	loadJointPositionsAndVelocitiesFromCores(mArticulationData);
 	jcalc<true>(mArticulationData);
 	mJCalcDirty = false;
 	initPathToRoot();
@@ -1236,17 +1283,38 @@ void immediate::PxReleaseArticulation(PxArticulationHandle articulation)
 	PxAlignedAllocator<64>().deallocate(articulation);
 }
 
+// Applies the joint changes PxSetJointData() recorded, as the unconstrained-velocity computation does. A cache is created, read and
+// written in the dof layout and with the joint frames these changes give.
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
 
@@ -1254,6 +1322,12 @@ void immediate::PxApplyArticulationCache(PxArticulationHandle articulation, PxAr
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
 }
 
@@ -1275,12 +1349,7 @@ void immediate::PxComputeUnconstrainedVelocities(PxArticulationHandle articulati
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
 
@@ -1301,12 +1370,7 @@ void immediate::PxComputeUnconstrainedVelocitiesTGS(PxArticulationHandle articul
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
 
@@ -1411,6 +1475,19 @@ bool immediate::PxSetMutableLinkData(const PxArticulationLinkHandle& link , cons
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
@@ -1432,8 +1509,8 @@ bool immediate::PxGetJointData(const PxArticulationLinkHandle& link, PxArticulat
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
@@ -1504,8 +1581,19 @@ bool immediate::PxSetJointData(const PxArticulationLinkHandle& link, const PxArt
 		core.drives[i]	= data.drives[i];
 		core.maxJointVelocity[i] = data.maxJointVelocity[i];
 
-		core.jointPos[i] = data.jointPos[i];
-		core.jointVel[i] = data.jointVel[i];
+		// Joint positions and velocities go into the low-level arrays at once, as Sc::ArticulationJointCore::setJointPosition() /
+		// setJointVelocity() do for a scene; an axis without a dof keeps the value in the joint core and starts from it when it gets one.
+		// Compared with the current value, which PxGetJointData() reports, so that passing back what it returned changes nothing.
+		if(readJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointPositions(), core.jointPos[i]) != data.jointPos[i])
+		{
+			core.jointPos[i] = data.jointPos[i];
+			writeJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointPositions(), data.jointPos[i]);
+		}
+		if(readJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointVelocities(), core.jointVel[i]) != data.jointVel[i])
+		{
+			core.jointVel[i] = data.jointVel[i];
+			writeJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointVelocities(), data.jointVel[i]);
+		}
 
 		// PT: joint motion read by jcalc in computeJointDof. 
 		if(core.motion[i]!=data.motion[i])
```

## Reproduction

The program (full source below) uses a fixed base and one link, 1 m long along x, with its joint at (0.5, 0, 0); no gravity; 1/60 s steps without contacts. Every case first reads back its own setup (a case whose setup did not take prints SETUP-INVALID), and the exit code is the number of failed cases.

- **S1**: a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s, its link placed at 0.5 rad.
- **S2**: a revolute joint about z at rest at 0 rad, then given a position of 0.3 rad and a velocity of -0.4 rad/s through `PxSetJointData()`.
- **S3**: a revolute joint moved from x (eTWIST) to z (eSWING2) with an eSWING2 position of 0.3 rad in the same `PxSetJointData()` call.
- **T**: the child frame of a joint turned 90 degrees about y through `PxSetJointData()`, then a position written through `PxApplyArticulationCache()`.
- **U**: a cache created for a spherical joint (3 dofs), used after `PxSetJointData()` locked both swings (1 dof); then, where that was refused, a cache created for 1 dof used after both swings were freed again.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| S1 | the joint reads 0 rad and 0 rad/s, after one step the link has snapped to 0 rad, and `PxGetJointData()` reports 0.5 rad | 0.5 rad and 0.7 rad/s; 0.5117 rad after one step |
| S2 | the joint still reads 0 rad and 0 rad/s, and `PxGetJointData()` reports 0.3 rad | 0.3 rad and -0.4 rad/s; 0.2933 rad after one step |
| S3 | eSWING2 reads 0 rad | 0.3 rad, and the link is turned 0.3 rad |
| T | the link is not turned (0 rad about y) | turned 1.5708 rad about y |
| U | no error; the copy overwrites the old cache, and applying it turns the link by 0.5 rad | one error for each call; the cache keeps its values and the link does not move |

Output with PhysX 5.9.0 (the same with the current `main`, and with only the fix for the dof layout changes):

```
[FAIL] S1 a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s: setup check its link was placed at 0.5000 rad (expected 0.5); right after the creation the joint reads 0.0000 rad and 0.0000 rad/s (expected 0.5 and 0.7); after one step 0.0000 rad (expected above 0.505: the 0.7 rad/s moved it), the link is turned 0.0000 rad (expected the same) and PxGetJointData reports 0.5000 rad (expected the same)
[FAIL] S2 a revolute joint about z at 0 rad given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData: setup check PxGetJointData and PxSetJointData accepted 1 1; right after the call the joint reads 0.0000 rad and 0.0000 rad/s (expected 0.3 and -0.4); after one step 0.0000 rad (expected between 0.28 and 0.295), the link is turned 0.0000 rad (expected the same) and PxGetJointData reports 0.3000 rad (expected the same)
[FAIL] S3 a revolute joint moved from twist to swing2 with a swing2 position of 0.3 rad in the same PxSetJointData call: setup check PxGetJointData and PxSetJointData accepted 1; after one step swing2 reads 0.0000 rad and the link is turned 0.0000 rad about z (expected 0.3 and 0.3)
[FAIL] T a joint frame turned 90 degrees about y through PxSetJointData, then a position written through PxApplyArticulationCache: setup check the link was turned 0.000000 rad about y before (expected 0), PxGetJointData and PxSetJointData accepted 1; right after the cache write the link is turned 0.0000 rad about y (expected 1.5708 either sign: placed with the new frame)
[FAIL] U a cache created before a joint change that altered the dof layout: setup check PxSetJointData accepted 1 0; after 3 -> 1 dofs PxCopyInternalStateToArticulationCache raised 0 error(s) and left the cache at -0.0000 / -0.0000 / -0.0000 (expected 1 and 7 / 7 / 7), PxApplyArticulationCache raised 0 error(s) and turned the link 0.500000 rad (expected 1 and 0); after 1 -> 3 dofs not run (the first cache was not refused, and a cache laid out for 1 dof would be written past its end); a cache created after the changes copies with 0 error(s) (expected 0)
0/5 cases passed
```

Output with the fix:

```
[PASS] S1 a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s: setup check its link was placed at 0.5000 rad (expected 0.5); right after the creation the joint reads 0.5000 rad and 0.7000 rad/s (expected 0.5 and 0.7); after one step 0.5117 rad (expected above 0.505: the 0.7 rad/s moved it), the link is turned 0.5117 rad (expected the same) and PxGetJointData reports 0.5117 rad (expected the same)
[PASS] S2 a revolute joint about z at 0 rad given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData: setup check PxGetJointData and PxSetJointData accepted 1 1; right after the call the joint reads 0.3000 rad and -0.4000 rad/s (expected 0.3 and -0.4); after one step 0.2933 rad (expected between 0.28 and 0.295), the link is turned 0.2933 rad (expected the same) and PxGetJointData reports 0.2933 rad (expected the same)
[PASS] S3 a revolute joint moved from twist to swing2 with a swing2 position of 0.3 rad in the same PxSetJointData call: setup check PxGetJointData and PxSetJointData accepted 1; after one step swing2 reads 0.3000 rad and the link is turned 0.3000 rad about z (expected 0.3 and 0.3)
[PASS] T a joint frame turned 90 degrees about y through PxSetJointData, then a position written through PxApplyArticulationCache: setup check the link was turned 0.000000 rad about y before (expected 0), PxGetJointData and PxSetJointData accepted 1; right after the cache write the link is turned -1.5708 rad about y (expected 1.5708 either sign: placed with the new frame)
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  PhysX error 4: PxApplyArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
[PASS] U a cache created before a joint change that altered the dof layout: setup check PxSetJointData accepted 1 1; after 3 -> 1 dofs PxCopyInternalStateToArticulationCache raised 1 error(s) and left the cache at 7.0000 / 7.0000 / 7.0000 (expected 1 and 7 / 7 / 7), PxApplyArticulationCache raised 1 error(s) and turned the link 0.000000 rad (expected 1 and 0); after 1 -> 3 dofs the copy raised 1 error(s) and left the cache at 7.0000 (expected 1 and 7); a cache created after the changes copies with 0 error(s) (expected 0)
5/5 cases passed
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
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
```

## Notes

- The program of the report about the dof layout changes passes all its cases with both fixes, and prints exactly the same as with that fix alone.
- `PxArticulationJointDataRC` has no field for the per-axis joint friction parameters (`PxJointFrictionParams`) that `PxArticulationJointReducedCoordinate::setFrictionParams()` sets in a scene. The joint cores start with zero friction parameters (`DyArticulationJointCore.h:126`), so immediate-mode joints only have the deprecated `frictionCoefficient`. Adding the field would change the public struct, so the fix above leaves it out.
- We build and test the CPU library only; the GPU code was not checked.
