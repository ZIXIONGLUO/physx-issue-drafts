# Immediate mode: after PxSetJointData() changes a joint's unlocked axes, joint state and drive targets are lost and the joint axes are not updated

## Summary

In immediate mode, `PxSetJointData()` can change which axes of a joint are unlocked, for example make a revolute joint spherical. That changes the dof layout of the articulation, and the next step lays the dofs out again, but:

1. the positions, velocities, forces and drive targets of every joint are lost: they are set to 0, or stay at their old place in the arrays;
2. the joints' motion matrices are not recomputed: a joint keeps moving about its old axis, or the matrices are uninitialized memory;
3. drive targets given in the same call are written to the old arrays before these are reallocated, past their end when the dof count grows.

Drive targets also live in two places that drift apart: `PxApplyArticulationCache()` writes only the per-dof arrays, so the next `PxSetJointData()` change reverts what it wrote, and `PxGetJointData()` does not return it. And every change of the dof count leaks 15 allocations.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

A fixed-base chain of two links 1 m long:

- Row 1: joint 1 is made spherical, then gravity acts. Left (PhysX 5.9.0): the chain does not move at all. Right (with the fix): it falls exactly like the grey chain, which was built spherical.
- Row 2: no gravity; joint 2 is at 0.5 rad and turns at 0.7 rad/s. Before step 31, joint 1 is made spherical. Left: joint 2 drops to 0 rad and 0 rad/s, and its link snaps straight. Right: joint 2 keeps turning.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

## Cause

Line numbers are at `517a0073`.

- `PxSetJointData()` only records the change (`physx/source/immediatemode/src/NpImmediateMode.cpp:1297-1370`). The next `PxComputeUnconstrainedVelocities()` applies it with `FeatherstoneArticulation::jcalc<true>()` (1127-1131; TGS: 1153-1157).
- `jcalc<true>()` (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:3171-3245`) writes the drive targets at the new offsets into the current arrays (3195-3205), and only then reallocates them if the dof total changed (3237-3244). `resizeJointData()` (149-176) zeroes the new arrays, leaves the motion matrices uninitialized, and does not free the old arrays.
- A joint's motion matrix is recomputed only if `jCalcUpdateFrames` is set (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:140-153`), and a type or motion change does not set it.
- Nothing carries per-dof values across a change of the layout. Revolute links are placed from their joint positions at every step, so they snap to the new positions; a spherical joint's link rotation is integrated, so a turn about an axis that got locked stays.
- `PxApplyArticulationCache()` writes drive targets only to the per-dof arrays, while `PxSetJointData()` and `PxGetJointData()` work on the joint cores, and `jcalc<true>()` rewrites the arrays from the cores.
- A scene handles all of this: when an articulation is added, it marks the joint frames, loads the per-dof state from the joint cores and places the links (`physx/source/physx/src/NpScene.cpp:1323`, `1383`; `physx/source/simulationcontroller/src/ScArticulationSim.cpp:273-276`), and its target setters write the per-dof arrays at once (`physx/source/simulationcontroller/src/ScArticulationJointCore.cpp:86-146`).

## Fix

A suggestion (2 files, +185 / -37 lines): every dof's state follows its (link, axis) through a change of the layout, and the joint cores hold every drive target.

- `immArticulation::applyJointDataChanges()` takes the place of the `jcalc<true>()` calls. When a joint's unlocked axes change, it lays the dofs out with the existing `setupDofs()` and carries positions, velocities and forces across by (link, axis); an axis that gets a dof starts at 0. It loads the drive targets from the joint cores and recomputes the joint frames, as a scene does when it adds an articulation.
- It places the link of each joint whose axes changed from the new joint positions; that link's descendants move with it, and every other link keeps its pose relative to its parent. A scene places every link, which drops the turn that a spherical joint with a locked axis can hold (see [spherical-joint-locked-axis-turn-dropped](../spherical-joint-locked-axis-turn-dropped/)); a change to another joint must not do that.
- `PxSetJointData()` writes changed drive targets to the per-dof arrays at once, and `PxApplyArticulationCache()` writes its targets to the joint cores too, so `PxGetJointData()` returns them. A joint-data struct read before such a cache write now sets the target back when it is passed to `PxSetJointData()`; read the joint data again after writing targets through a cache.
- `resizeJointData()` frees the arrays it replaces.
- The dof of an axis is looked up through `dofIds`, not `invDofIds`, whose entry is stale for an axis locked after an earlier layout (#506).

The scene path is not affected, and there is no cost per step when nothing changed.

```diff
diff --git a/physx/source/immediatemode/src/NpImmediateMode.cpp b/physx/source/immediatemode/src/NpImmediateMode.cpp
index 829e6d4ed..165ce3539 100644
--- a/physx/source/immediatemode/src/NpImmediateMode.cpp
+++ b/physx/source/immediatemode/src/NpImmediateMode.cpp
@@ -142,6 +142,8 @@ namespace
 						PxU32							addLink(const PxU32 parent, const PxArticulationLinkDataRC& data);
 			
 						void							complete();
+						// applies the joint changes recorded by PxSetJointData (see the definition)
+						void							applyJointDataChanges();
 
 						PxArray<Dy::ArticulationLink>		mLinks;
 						PxArray<PxsBodyCore>				mBodyCores;
@@ -979,6 +981,128 @@ PxU32 immArticulation::addLink(const PxU32 parentIndex, const PxArticulationLink
 	return index;
 }
 
+// Loads the drive targets of every dof from the joint cores into the low-level arrays, as Sc::ArticulationSim::initializeConfiguration()
+// does for an articulation added to a scene. The joint cores hold every target: PxSetJointData() and PxApplyArticulationCache() write them.
+static void loadDriveTargetsFromCores(ArticulationData& data)
+{
+	const ArticulationLink* links = data.getLinks();
+	PxReal* targetPositions = data.getJointTargetPositions();
+	PxReal* targetVelocities = data.getJointTargetVelocities();
+	const PxU32 linkCount = data.getLinkCount();
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		const ArticulationJointCore* joint = links[linkID].inboundJoint;
+		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+		{
+			const PxU8 axis = joint->dofIds[i];
+			targetPositions[jointDatum.jointOffset + i] = joint->targetP[axis];
+			targetVelocities[jointDatum.jointOffset + i] = joint->targetV[axis];
+		}
+	}
+}
+
+// True when the unlocked axes of a joint differ from the axes its dofs are laid out for. dofIds describe the layout the low-level arrays
+// follow until ArticulationData::setupDofs() runs again, and list the axes in axis order, so equal axis sets mean an equal layout.
+static bool jointAxesChanged(const ArticulationJointCore& joint, const ArticulationJointCoreData& jointDatum)
+{
+	PxU32 laidOutAxes = 0;
+	for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+		laidOutAxes |= 1u << joint.dofIds[i];
+	PxU32 unlockedAxes = 0;
+	for(PxU32 axis = 0; axis < PxArticulationAxis::eCOUNT; ++axis)
+	{
+		if(joint.motion[axis] != PxArticulationMotion::eLOCKED)
+			unlockedAxes |= 1u << axis;
+	}
+	return laidOutAxes != unlockedAxes;
+}
+
+// Applies the joint changes recorded by PxSetJointData(). When the unlocked axes of a joint changed, its dofs are laid out again, the dof
+// offsets of the joints after it in link order move if its dof count changed, and setupDofs() reallocates the per-dof arrays if the dof
+// total changed. Positions, velocities and forces are then carried across by (link, axis); an axis that gets a dof starts at 0, as every
+// axis does when immediate mode creates an articulation. The drive targets are loaded from the joint cores, as a scene does when it adds an
+// articulation (Sc::ArticulationSim::initializeConfiguration()). A scene then places every link from the joint positions (updateKinematic()).
+// Here only the link of a joint whose axes changed is placed that way, which drops its rotation about an axis that got locked and, for a
+// spherical joint, a rotation it held about an axis that got unlocked; the descendants of that link move with it. Every other link keeps its
+// pose relative to its parent: a spherical joint's link can hold a rotation its joint positions do not.
+void immArticulation::applyJointDataChanges()
+{
+	ArticulationData& data = mArticulationData;
+	const ArticulationLink* links = data.getLinks();
+	const PxU32 linkCount = data.getLinkCount();
+	PxArray<PxU8> axesChanged(linkCount, 0);
+	bool layoutChanged = false;
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		axesChanged[linkID] = jointAxesChanged(*links[linkID].inboundJoint, data.getJointData(linkID));
+		layoutChanged = layoutChanged || axesChanged[linkID];
+	}
+	if(!layoutChanged)
+	{
+		data.setupDofs();	// the layout stays, but a motion may have switched between free and limited
+		jcalc<true>(data);
+		return;
+	}
+
+	const PxU32 oldDofs = data.getDofs();
+	PxArray<PxU32> oldDof(linkCount * PxArticulationAxis::eCOUNT, 0xffffffff);	// the old dof of each (link, axis)
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+			oldDof[linkID * PxArticulationAxis::eCOUNT + links[linkID].inboundJoint->dofIds[i]] = jointDatum.jointOffset + i;
+	}
+	PxArray<PxReal> old(oldDofs * 3);
+	if(oldDofs)
+	{
+		PxMemCopy(old.begin(), data.getJointPositions(), sizeof(PxReal) * oldDofs);
+		PxMemCopy(old.begin() + oldDofs, data.getJointVelocities(), sizeof(PxReal) * oldDofs);
+		PxMemCopy(old.begin() + 2 * oldDofs, data.getJointForces(), sizeof(PxReal) * oldDofs);
+	}
+
+	data.setupDofs();
+
+	PxReal* positions = data.getJointPositions();
+	PxReal* velocities = data.getJointVelocities();
+	PxReal* forces = data.getJointForces();
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		ArticulationJointCore* joint = links[linkID].inboundJoint;
+		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+		{
+			const PxU32 dof = jointDatum.jointOffset + i;
+			const PxU32 from = oldDof[linkID * PxArticulationAxis::eCOUNT + joint->dofIds[i]];
+			positions[dof] = from != 0xffffffff ? old[from] : 0.0f;
+			velocities[dof] = from != 0xffffffff ? old[oldDofs + from] : 0.0f;
+			forces[dof] = from != 0xffffffff ? old[2 * oldDofs + from] : 0.0f;
+		}
+		joint->jCalcUpdateFrames = true;	// the motion matrices are stored at the dof offsets
+	}
+	loadDriveTargetsFromCores(data);
+	jcalc<true>(data);
+
+	PxArray<PxTransform> before(linkCount);
+	for(PxU32 linkID = 0; linkID < linkCount; ++linkID)
+		before[linkID] = links[linkID].bodyCore->body2World;
+	teleportLinks(data);	// every link from the joint positions
+	PxArray<PxTransform> relative(linkCount);	// to the parent: from the joint positions where the axes changed, as before elsewhere
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		const PxU32 parent = links[linkID].parent;
+		relative[linkID] = axesChanged[linkID] ? links[parent].bodyCore->body2World.transformInv(links[linkID].bodyCore->body2World)
+											   : before[parent].transformInv(before[linkID]);
+	}
+	PxArray<PxU8> moved(linkCount, 0);
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)	// a parent comes before its children
+	{
+		const PxU32 parent = links[linkID].parent;
+		moved[linkID] = axesChanged[linkID] || moved[parent];
+		links[linkID].bodyCore->body2World = moved[linkID] ? links[parent].bodyCore->body2World * relative[linkID] : before[linkID];
+	}
+}
+
 void immArticulation::complete()
 {
 	// Based on Sc::ArticulationSim::checkResize()
@@ -989,6 +1113,7 @@ void immArticulation::complete()
 
 	const PxU32 linkSize = mLinks.size();
 	setupLinks(linkSize, const_cast<ArticulationLink*>(mLinks.begin()));
+	loadDriveTargetsFromCores(mArticulationData);
 	jcalc<true>(mArticulationData);
 	mJCalcDirty = false;
 	initPathToRoot();
@@ -1103,6 +1228,27 @@ void immediate::PxApplyArticulationCache(PxArticulationHandle articulation, PxAr
 	bool shouldWake = false;
 	immArticulation* immArt = static_cast<immArticulation *>(articulation);
 	immArt->applyCache(cache, flag, shouldWake);
+
+	// Drive targets written through the cache go into the joint cores too, as PxSetJointData() writes them: PxGetJointData() returns them,
+	// PxSetJointData() compares against them, and a change of the dof layout loads them.
+	if(flag & (PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS | PxArticulationCacheFlag::eJOINT_TARGET_VELOCITIES))
+	{
+		const ArticulationData& data = immArt->mArticulationData;
+		const PxU32 linkCount = data.getLinkCount();
+		for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+		{
+			ArticulationJointCore* joint = data.getLink(linkID).inboundJoint;
+			const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+			for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+			{
+				const PxU32 dof = jointDatum.jointOffset + i;
+				if(flag & PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS)
+					joint->targetP[joint->dofIds[i]] = cache.jointTargetPositions[dof];
+				if(flag & PxArticulationCacheFlag::eJOINT_TARGET_VELOCITIES)
+					joint->targetV[joint->dofIds[i]] = cache.jointTargetVelocities[dof];
+			}
+		}
+	}
 }
 
 void immediate::PxReleaseArticulationCache(PxArticulationCache& cache)
@@ -1127,7 +1273,7 @@ void immediate::PxComputeUnconstrainedVelocities(PxArticulationHandle articulati
 	if(immArt->mJCalcDirty)
 	{
 		immArt->mJCalcDirty = false;
-		immArt->jcalc<true>(immArt->mArticulationData);
+		immArt->applyJointDataChanges();
 	}
 	immArt->immComputeUnconstrainedVelocitiesPGS(dt, gravity, invLengthScale);
 }
@@ -1153,7 +1299,7 @@ void immediate::PxComputeUnconstrainedVelocitiesTGS(PxArticulationHandle articul
 	if(immArt->mJCalcDirty)
 	{
 		immArt->mJCalcDirty = false;
-		immArt->jcalc<true>(immArt->mArticulationData);
+		immArt->applyJointDataChanges();
 	}
 	immArt->immComputeUnconstrainedVelocitiesTGS(dt, totalDt, invDt, invTotalDt, gravity, invLengthScale);
 }
@@ -1292,6 +1438,21 @@ static bool samePoses(const PxTransform& pose0, const PxTransform& pose1)
 	return (pose0.p == pose1.p) && (pose0.q == pose1.q);
 }
 
+// Writes the value of one joint axis into a per-dof array, in the layout the arrays follow now; nothing if the axis has no dof there. The
+// dof is looked up through dofIds: the invDofIds entry of an axis locked after an earlier layout is stale (#506).
+static void writeJointAxisValue(const ArticulationData& data, PxU32 linkIndex, const Dy::ArticulationJointCore& core, PxU32 axis, PxReal* perDof, PxReal value)
+{
+	const ArticulationJointCoreData& jointDatum = data.getJointData(linkIndex);
+	for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+	{
+		if(core.dofIds[i] == axis)
+		{
+			perDof[jointDatum.jointOffset + i] = value;
+			return;
+		}
+	}
+}
+
 // PT: this is not super efficient if you only want to change one parameter. We could consider adding individual, atomic accessors (but that would
 // bloat the API) or flags to validate the desired parameters.
 bool immediate::PxSetJointData(const PxArticulationLinkHandle& link, const PxArticulationJointDataRC& data)
@@ -1345,18 +1506,18 @@ bool immediate::PxSetJointData(const PxArticulationLinkHandle& link, const PxArt
 			immArt->mJCalcDirty = true;
 		}
 
-		// PT: targetP read by jcalc
+		// Drive targets go into the low-level arrays at once, as Sc::ArticulationJointCore::setTargetP() / setTargetV() do for a scene.
+		// An axis without a dof gets the joint core's value when it gets a dof.
 		if(core.targetP[i] != data.targetPos[i])
 		{
 			core.setTargetP(PxArticulationAxis::Enum(i), data.targetPos[i]);
-			immArt->mJCalcDirty = true;
+			writeJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointTargetPositions(), data.targetPos[i]);
 		}
 
-		// PT: targetV read by jcalc
 		if(core.targetV[i] != data.targetVel[i])
 		{
 			core.setTargetV(PxArticulationAxis::Enum(i), data.targetVel[i]);
-			immArt->mJCalcDirty = true;
+			writeJointAxisValue(immArt->mArticulationData, index, core, i, immArt->mArticulationData.getJointTargetVelocities(), data.targetVel[i]);
 		}
 
 
diff --git a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
index b82d8431c..531ff64b0 100644
--- a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
+++ b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
@@ -148,6 +148,23 @@ namespace Dy
 
 	void ArticulationData::resizeJointData(const PxU32 dofs)
 	{
+		// Free the arrays this replaces: immediate mode resizes a live articulation when its dof total changes. PX_FREE ignores NULL.
+		PX_FREE(mJointAcceleration);
+		PX_FREE(mJointVelocity);
+		PX_FREE(mJointNewVelocity);
+		PX_FREE(mJointPosition);
+		PX_FREE(mJointForce);
+		PX_FREE(mJointTargetPositions);
+		PX_FREE(mJointTargetVelocities);
+		PX_FREE(mPosIterJointVelocities);
+		PX_FREE(mDeferredQstZ);
+		PX_FREE(mIsW);
+		PX_FREE(qstZIc);
+		PX_FREE(qstZIntIc);
+		PX_FREE(mMotionMatrix);
+		PX_FREE(mWorldMotionMatrix);
+		PX_FREE(mISInvStIS);
+
 		mDofCapacity = dofs;
 		// PT: these could be allocated in a single linear array to further reduce the size of the class.
 		mJointAcceleration = PX_ALLOCATE(PxReal, dofs, "mJointAcceleration");
@@ -3171,6 +3188,7 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 	template<bool immediateMode>
 	void FeatherstoneArticulation::jcalc(ArticulationData& data)
 	{
+		// Both paths lay the dofs out with ArticulationData::setupDofs() before this; immediateMode no longer changes anything here.
 		const ArticulationLink* PX_RESTRICT links = data.getLinks();
 		ArticulationJointCoreData* PX_RESTRICT jointData = data.getJointData();
 		PxQuat* PX_RESTRICT relativeQuats = data.getRelativeQuat();
@@ -3178,8 +3196,6 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 
 		const PxU32 linkCount = data.getLinkCount();
 
-		PxU32 totalDof = 0;
-
 		for (PxU32 linkID = 1; linkID < linkCount; ++linkID)
 		{
 			const ArticulationLink& link = links[linkID];
@@ -3188,26 +3204,6 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 
 			PX_CHECK_AND_RETURN(joint->jointType != PxArticulationJointType::eUNDEFINED, "FeatherstoneArticulation::jcalc application need to define valid joint type and motion");
 
-			// AD: only used in immediate mode because we don't have the llArticulation there to write directly.
-			if (immediateMode)
-			{
-				// compute joint dof
-				const PxU32 dof = jointDatum.configureJointDofs(joint);
-				PxReal* PX_RESTRICT jointTargetPositions = data.getJointTargetPositions();
-				PxReal* PX_RESTRICT jointTargetVelocities = data.getJointTargetVelocities();
-
-				for(PxU32 dofId = 0; dofId < dof; ++dofId)
-				{
-					PxU32 id = totalDof + dofId;
-					PxU32 llDofId = joint->dofIds[dofId];
-					jointTargetPositions[id] = joint->targetP[llDofId];
-					jointTargetVelocities[id] = joint->targetV[llDofId];
-				}
-
-				jointDatum.jointOffset = totalDof;
-				totalDof += dof;
-			}
-
 			// PT: we now compute the joint axes on-the-fly (as we do in the GPU version) instead of storing them
 			Cm::UnAlignedSpatialVector jointAxis[DY_MAX_DOF];
 			{
@@ -3233,15 +3229,6 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 								relativeQuats[linkID],
 								jointDatum.nbDof);
 		}
-
-		if(immediateMode)
-		{
-			if(totalDof != data.getDofs())
-			{
-				data.resizeJointData(totalDof);
-			}
-			data.setDofs(totalDof);
-		} 
 	}
 
 	//compute link's spatial inertia tensor
```

## Reproduction

The program below prints each case with PASS or FAIL; the exit code is the number of failed cases. Every case compares with a chain built with the final structure, or with values it wrote itself.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| C: drive targets given with a revolute -> spherical change | lost (0 rad) | kept |
| D, D2: that change, then gravity | the chain does not move | it falls like a chain built spherical |
| E, E2: the joint behind the change | its position, speed, force and target drop to 0 | kept |
| F1, F2: a revolute joint moved to another axis | the new axis starts at the old angle; the link does not fall | it starts at 0 and falls like a joint built that way |
| G, K: drive targets written through a cache | reverted, and not returned by `PxGetJointData()` | kept and returned |
| H: 20 changes of the dof count | 240 more allocations alive | none |
| I, J: an axis locked while the joint is turned about it | the turn stays in the link | the link is placed without it |
| L: the joint before a spherical joint holding a turn changes axes | its link is not placed | placed, and the spherical joint's link moves with it, turn and all |

Cases C, D, D2, E, E2 and H read motion matrices that nothing initialized, and most of them write past the end of the old arrays, so with PhysX 5.9.0 their numbers can change from run to run: in 200 runs, each in its own process, D2 and E2 gave 3 and 5 different outputs (the same on `main`), always failing. With the fix every case gave the same output in every run.

Output with PhysX 5.9.0 (one run):

```
C    revolute -> spherical (1 -> 3 dofs), with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData() call
       drive targets after the change: 0.0000 / 0.0000 / 0.0000 rad (expected 0.11 / 0.22 / 0.33; before the change 0.1000 rad)  => FAIL
D    joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity (PGS), against a chain built spherical
       links 1 and 2 end 0.3442 m and 0.8171 m from the built chain's (expected 0; the built chain's link 2 moved 0.8171 m)  => FAIL
D2   joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity (TGS), against a chain built spherical
       links 1 and 2 end 0.3378 m and 0.8092 m from the built chain's (expected 0; the built chain's link 2 moved 0.8092 m)  => FAIL
E    joint 1 revolute -> spherical (1 -> 3 dofs) while joint 2 holds 0.5 rad, 0.7 rad/s, 1.5 N m and a drive target of 0.25 rad
       joint 2 one step later: 0.0000 rad, 0.0000 rad/s, 0.0000 N m, target 0.0000 rad
       in a chain built that way: 0.5123 rad, 0.7361 rad/s, 1.5000 N m, target 0.2500 rad; link 2 0.2530 m apart (expected the same)  => FAIL
E2   joint 1 spherical -> revolute (3 -> 1 dofs) while joint 2 holds 0.5 rad, 0.7 rad/s, 1.5 N m and a drive target of 0.25 rad
       joint 2 one step later: 0.0000 rad, 0.0000 rad/s, 0.0000 N m, target 0.0000 rad
       in a chain built that way: 0.5120 rad, 0.7182 rad/s, 1.5000 N m, target 0.2500 rad; link 2 0.2532 m apart (expected the same)  => FAIL
F1   a revolute joint at 0.3 rad moved from x (twist) to z (swing2), one dof before and after
       the new axis starts at 0.3000 rad (expected 0, as every axis does when immediate mode creates an articulation; before: 0.3000 rad)  => FAIL
F2   the same move, then 30 steps under gravity, against a joint built on z
       the link ends 0.2175 m from the built joint's (expected 0; the built joint's link moved 0.2175 m)  => FAIL
G    joint 1's drive target written through PxApplyArticulationCache(), then joint 2's target changed through PxSetJointData()
       joint 2's target right after: 0.0000 rad; one step later joint 1 0.0000 rad, joint 2 0.2000 rad (expected 0.2, 0.4, 0.2; joint 1 read 0.4000 rad after the cache write)  => FAIL
H    10 cycles of revolute -> spherical -> revolute on joint 1 (20 changes of the dof total)
       allocations alive after cycle 2: 191, after cycle 10: 431 (expected equal)  => FAIL
I    a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs; PGS), against a joint built without swing1
       30 steps later the link is 0.4000 rad and 0.1987 m from the built joint's (expected 0; before the change it was turned 0.4000 rad)  => FAIL
J    a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs; TGS), against a joint built without swing1
       30 steps later the link is 0.4000 rad and 0.1987 m from the built joint's (expected 0; before the change it was turned 0.4000 rad)  => FAIL
K    a drive target of 0.4 rad written through PxApplyArticulationCache(), read with PxGetJointData(), then set to 0 with PxSetJointData()
       PxGetJointData() returns 0.0000 rad, and after setting 0 the target is 0.4000 rad (expected 0.4 and 0; the cache reads 0.4000 rad)  => FAIL
L    joint 2, spherical with twist locked, holds a turn about twist; then joint 1, turned about twist, moves from twist to swing2
       before: link 1 turned 0.2924 rad; link 2 turned 1.5081 rad from link 1 (1.5061 rad about twist), joint 2's positions 0.0001 and 0.0952 rad
       one step after the change: link 1 0.2924 rad (expected 0: placed from its new position); link 2 moved 0.0000 rad and 0.0000 m relative to link 1 (expected 0)  => FAIL
0/13 cases passed
```

Output with the fix:

```
C    revolute -> spherical (1 -> 3 dofs), with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData() call
       drive targets after the change: 0.1100 / 0.2200 / 0.3300 rad (expected 0.11 / 0.22 / 0.33; before the change 0.1000 rad)  => PASS
D    joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity (PGS), against a chain built spherical
       links 1 and 2 end 0.0000 m and 0.0000 m from the built chain's (expected 0; the built chain's link 2 moved 0.8171 m)  => PASS
D2   joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity (TGS), against a chain built spherical
       links 1 and 2 end 0.0000 m and 0.0000 m from the built chain's (expected 0; the built chain's link 2 moved 0.8092 m)  => PASS
E    joint 1 revolute -> spherical (1 -> 3 dofs) while joint 2 holds 0.5 rad, 0.7 rad/s, 1.5 N m and a drive target of 0.25 rad
       joint 2 one step later: 0.5123 rad, 0.7361 rad/s, 1.5000 N m, target 0.2500 rad
       in a chain built that way: 0.5123 rad, 0.7361 rad/s, 1.5000 N m, target 0.2500 rad; link 2 0.0000 m apart (expected the same)  => PASS
E2   joint 1 spherical -> revolute (3 -> 1 dofs) while joint 2 holds 0.5 rad, 0.7 rad/s, 1.5 N m and a drive target of 0.25 rad
       joint 2 one step later: 0.5120 rad, 0.7182 rad/s, 1.5000 N m, target 0.2500 rad
       in a chain built that way: 0.5120 rad, 0.7182 rad/s, 1.5000 N m, target 0.2500 rad; link 2 0.0000 m apart (expected the same)  => PASS
F1   a revolute joint at 0.3 rad moved from x (twist) to z (swing2), one dof before and after
       the new axis starts at 0.0000 rad (expected 0, as every axis does when immediate mode creates an articulation; before: 0.3000 rad)  => PASS
F2   the same move, then 30 steps under gravity, against a joint built on z
       the link ends 0.0000 m from the built joint's (expected 0; the built joint's link moved 0.2175 m)  => PASS
G    joint 1's drive target written through PxApplyArticulationCache(), then joint 2's target changed through PxSetJointData()
       joint 2's target right after: 0.2000 rad; one step later joint 1 0.4000 rad, joint 2 0.2000 rad (expected 0.2, 0.4, 0.2; joint 1 read 0.4000 rad after the cache write)  => PASS
H    10 cycles of revolute -> spherical -> revolute on joint 1 (20 changes of the dof total)
       allocations alive after cycle 2: 56, after cycle 10: 56 (expected equal)  => PASS
I    a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs; PGS), against a joint built without swing1
       30 steps later the link is 0.0000 rad and 0.0000 m from the built joint's (expected 0; before the change it was turned 0.4000 rad)  => PASS
J    a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs; TGS), against a joint built without swing1
       30 steps later the link is 0.0000 rad and 0.0000 m from the built joint's (expected 0; before the change it was turned 0.4000 rad)  => PASS
K    a drive target of 0.4 rad written through PxApplyArticulationCache(), read with PxGetJointData(), then set to 0 with PxSetJointData()
       PxGetJointData() returns 0.4000 rad, and after setting 0 the target is 0.0000 rad (expected 0.4 and 0; the cache reads 0.4000 rad)  => PASS
L    joint 2, spherical with twist locked, holds a turn about twist; then joint 1, turned about twist, moves from twist to swing2
       before: link 1 turned 0.2924 rad; link 2 turned 1.5081 rad from link 1 (1.5061 rad about twist), joint 2's positions 0.0001 and 0.0952 rad
       one step after the change: link 1 0.0000 rad (expected 0: placed from its new position); link 2 moved 0.0000 rad and 0.0000 m relative to link 1 (expected 0)  => PASS
13/13 cases passed
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name; without arguments all cases run.

<details>
<summary>Source</summary>

```cpp
// Immediate mode: PxSetJointData() changes to the unlocked axes of a joint, and drive targets. When a change alters the dof layout, the next
// unconstrained-velocity computation lays the dofs out again without carrying any per-dof value across and without recomputing the motion
// matrices. Fixed-base chains along x, 1/60 s steps without contacts. Arguments: the names of the cases to run (default: all); the exit code
// is the number of failed cases.
//   C   drive targets set in the same call as a revolute -> spherical change (1 -> 3 dofs)
//   D   after that change, 30 steps under gravity against a chain built spherical (PGS); D2 the same with TGS
//   E   position, velocity, force and drive target of the joint behind such a change; E2 the same for spherical -> revolute
//   F1  a revolute joint moved from x to z (one dof before and after): where the new axis starts; F2 30 steps under gravity after it
//   G   a drive target written through PxApplyArticulationCache(), then another joint's target changed through PxSetJointData()
//   H   10 cycles of revolute -> spherical -> revolute: allocations alive
//   I   a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs; PGS); J the same with TGS
//   K   a drive target written through PxApplyArticulationCache(), read with PxGetJointData() and set to 0 with PxSetJointData()
//   L   a spherical joint with twist locked holds a turn about twist; then the joint before it, turned about twist, moves to swing2: that
//       joint's link is placed from its new position, and the spherical joint's link moves with it
// Every case compares with a chain built with the final structure, or with values it wrote itself. A case whose setup did not take prints
// SETUP-INVALID instead of PASS or FAIL.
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
    printf("C    revolute -> spherical (1 -> 3 dofs), with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData() call\n");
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

    printf("       drive targets after the change: %.4f / %.4f / %.4f rad (expected 0.11 / 0.22 / 0.33; before the change %.4f rad)", t0, t1, t2,
        before);
    const bool setup = set && PxAbs(before - 0.1f) < 1e-5f;
    return verdict(setup && PxAbs(t0 - 0.11f) < 1e-5f && PxAbs(t1 - 0.22f) < 1e-5f && PxAbs(t2 - 0.33f) < 1e-5f, setup);
}

static bool caseMotionAfterGrowth(bool tgs)   // D, D2
{
    printf("%-4s joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity (%s), against a chain built spherical\n", tgs ? "D2" : "D",
        tgs ? "TGS" : "PGS");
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
    printf("       links 1 and 2 end %.4f m and %.4f m from the built chain's (expected 0; the built chain's link 2 moved %.4f m)", d1, d2, moved);
    const bool setup = changed && moved > 0.05f;
    return verdict(setup && d1 < 1e-4f && d2 < 1e-4f, setup);
}

static bool caseStateBehindChange(bool grow)   // E, E2
{
    printf("%-4s joint 1 %s (%s dofs) while joint 2 holds 0.5 rad, 0.7 rad/s, 1.5 N m and a drive target of 0.25 rad\n", grow ? "E" : "E2",
        grow ? "revolute -> spherical" : "spherical -> revolute", grow ? "1 -> 3" : "3 -> 1");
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

    printf("       joint 2 one step later: %.4f rad, %.4f rad/s, %.4f N m, target %.4f rad\n", vx[0], vx[1], vx[2], vx[3]);
    printf("       in a chain built that way: %.4f rad, %.4f rad/s, %.4f N m, target %.4f rad; link 2 %.4f m apart (expected the same)", vz[0], vz[1],
        vz[2], vz[3], dLink);
    const bool setup = changed && PxAbs(vz[0] - 0.5f) < 0.1f && PxAbs(vz[1] - 0.7f) < 0.5f && PxAbs(vz[2] - 1.5f) < 1e-6f && PxAbs(vz[3] - 0.25f) < 1e-6f;
    return verdict(setup && worst < 1e-5f && dLink < 1e-4f, setup);
}

static bool caseF1()
{
    printf("F1   a revolute joint at 0.3 rad moved from x (twist) to z (swing2), one dof before and after\n");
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

    printf("       the new axis starts at %.4f rad (expected 0, as every axis does when immediate mode creates an articulation; before: %.4f rad)",
        position, written);
    const bool setup = changed && PxAbs(written - 0.3f) < 1e-5f;
    return verdict(setup && PxAbs(position) < 1e-5f, setup);
}

static bool caseF2()
{
    printf("F2   the same move, then 30 steps under gravity, against a joint built on z\n");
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
    printf("       the link ends %.4f m from the built joint's (expected 0; the built joint's link moved %.4f m)", d, moved);
    const bool setup = changed && moved > 0.05f;
    return verdict(setup && d < 1e-4f, setup);
}

static bool caseG()
{
    printf("G    joint 1's drive target written through PxApplyArticulationCache(), then joint 2's target changed through PxSetJointData()\n");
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

    printf("       joint 2's target right after: %.4f rad; one step later joint 1 %.4f rad, joint 2 %.4f rad (expected 0.2, 0.4, 0.2; joint 1 read %.4f rad"
        " after the cache write)", secondAtOnce, first, second, written);
    const bool setup = set && PxAbs(written - 0.4f) < 1e-6f;
    return verdict(setup && PxAbs(secondAtOnce - 0.2f) < 1e-6f && PxAbs(first - 0.4f) < 1e-6f && PxAbs(second - 0.2f) < 1e-6f, setup);
}

static bool caseH()
{
    printf("H    10 cycles of revolute -> spherical -> revolute on joint 1 (20 changes of the dof total)\n");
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

    printf("       allocations alive after cycle 2: %lld, after cycle 10: %lld (expected equal)", liveAfter2, liveAfter10);
    return verdict(changed && liveAfter10 == liveAfter2, changed);
}

static bool caseLockedRotation(bool tgs)   // I, J
{
    printf("%-4s a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs; %s), against a joint built without swing1\n", tgs ? "J" : "I",
        tgs ? "TGS" : "PGS");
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
    printf("       30 steps later the link is %.4f rad and %.4f m from the built joint's (expected 0; before the change it was turned %.4f rad)", angle, d,
        rotated);
    const bool setup = changed && PxAbs(rotated - 0.4f) < 1e-4f;
    return verdict(setup && angle < 1e-4f && d < 1e-4f, setup);
}

static bool caseK()
{
    printf("K    a drive target of 0.4 rad written through PxApplyArticulationCache(), read with PxGetJointData(), then set to 0 with PxSetJointData()\n");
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

    printf("       PxGetJointData() returns %.4f rad, and after setting 0 the target is %.4f rad (expected 0.4 and 0; the cache reads %.4f rad)", got,
        after, written);
    const bool setup = set && PxAbs(written - 0.4f) < 1e-6f;
    return verdict(setup && PxAbs(got - 0.4f) < 1e-6f && PxAbs(after) < 1e-6f, setup);
}

static bool caseL()
{
    printf("L    joint 2, spherical with twist locked, holds a turn about twist; then joint 1, turned about twist, moves from twist to swing2\n");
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
    printf("       before: link 1 turned %.4f rad; link 2 turned %.4f rad from link 1 (%.4f rad about twist), joint 2's positions %.4f and %.4f rad\n",
        link1Before, turned, aboutTwist, swing1, swing2);
    printf("       one step after the change: link 1 %.4f rad (expected 0: placed from its new position); link 2 moved %.4f rad and %.4f m relative to"
        " link 1 (expected 0)", link1After, angle, d);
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
```

</details>

## Notes

- The joint positions and velocities in `PxArticulationJointDataRC` are not applied at all in immediate mode, which is also why an axis that gets a dof starts at 0. We report that separately ([immediate-mode-joint-data-positions-and-caches](../immediate-mode-joint-data-positions-and-caches/)), together with caches made before a change of the dof count.
- `jcalc()` keeps its `immediateMode` parameter, which no longer changes anything, to keep the diff small.
- We build and test the CPU library only.
