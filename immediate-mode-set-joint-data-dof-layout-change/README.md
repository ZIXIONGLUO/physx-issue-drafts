# Immediate-mode articulations: after PxSetJointData() changes the unlocked axes of a joint, drive targets and joint state are lost and the motion matrices are not recomputed

## Summary

In immediate mode, `PxSetJointData()` only records a joint change. The next `PxComputeUnconstrainedVelocities()` (or the TGS version) applies it by calling `FeatherstoneArticulation::jcalc<true>()`. When the change alters the unlocked axes of a joint (its motions), the dof layout of the articulation changes, and `jcalc<true>()`:

1. writes the drive targets at the new dof offsets into the current joint arrays, and only afterwards reallocates the arrays when the dof total changed (`ArticulationData::resizeJointData()`). The new target arrays are zeroed, so the targets are lost. When the dof total grows, the writes can go past the end of the old arrays.
2. does not recompute the motion matrices. `ArticulationJointCore::setJointFrame()` recomputes a joint's motion matrix only when `jCalcUpdateFrames` is set, and nothing sets it on a type or motion change. After a reallocation the motion matrices are uninitialized memory; with the same dof total the joint keeps its old axis; the joints behind the changed one have moved offsets and are not recomputed either.
3. does not carry any per-dof state to the new layout. The reallocation zeroes the positions, velocities and forces of every joint; with the same dof total they stay at the old offsets. Revolute and prismatic link poses are rebuilt from the joint positions at every step, so changing one joint snaps the links of the other joints back to joint position 0. A spherical joint's link pose is integrated instead, so a rotation about an axis that gets locked stays in the pose for good.

Independently of layout changes, drive targets are kept in two places that drift apart: the joint cores, which `PxSetJointData()` writes and compares against and `PxGetJointData()` returns, and the low-level arrays, which the solver and the cache use. `PxApplyArticulationCache()` writes only the low-level arrays, and `jcalc<true>()` rewrites all of them from the joint cores:

4. A drive target written through `PxApplyArticulationCache()` is reverted by the next `PxSetJointData()` change of a pose, type, motion or target of any joint. `PxGetJointData()` does not return it, and setting it back to the value `PxGetJointData()` returned has no effect, because the comparison in `PxSetJointData()` finds nothing changed. A target changed through `PxSetJointData()` reads back through `PxCopyInternalStateToArticulationCache()` only after the next unconstrained-velocity computation.
5. `resizeJointData()` does not free the arrays it replaces: every change of the dof total leaks 15 allocations.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows two cases of the reproduction program below. It is drawn from the link poses at every step, recorded by a separate program that includes the reproduction program. Fixed base; every link is 1 m long and starts horizontal; joint 1 is a revolute joint about X (along the chain), joint 2 a revolute joint about Z.

- Row 1 (case D): `PxSetJointData()` makes joint 1 spherical, then gravity acts. Left (PhysX 5.9.0): the chain does not move at all. The grey chain behind it was built spherical from the start. Right (with the fix): the changed chain falls exactly like the grey one.
- Row 2 (case E with only a joint position and velocity): no gravity; joint 2 is at 0.5 rad and turns at 0.7 rad/s. Before step 31, `PxSetJointData()` makes joint 1 spherical. Left: joint 2 drops to 0 rad and 0 rad/s at once; its link snaps straight and stays there. Right: joint 2 keeps its angle and keeps turning.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. The current `main` (`da950a3`) has the same code and fails the same cases.

## Cause

Line numbers are at `517a0073`.

`FeatherstoneArticulation::jcalc<immediateMode>()` (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:3171-3245`) configures each joint's dofs and writes its drive targets at the new offsets into the current arrays (3195-3205); only after the loop does it reallocate the arrays (3237-3244):

```cpp
if (immediateMode)
{
    // compute joint dof
    const PxU32 dof = jointDatum.configureJointDofs(joint);
    PxReal* PX_RESTRICT jointTargetPositions = data.getJointTargetPositions();
    PxReal* PX_RESTRICT jointTargetVelocities = data.getJointTargetVelocities();

    for(PxU32 dofId = 0; dofId < dof; ++dofId)
    {
        PxU32 id = totalDof + dofId;
        PxU32 llDofId = joint->dofIds[dofId];
        jointTargetPositions[id] = joint->targetP[llDofId];
        jointTargetVelocities[id] = joint->targetV[llDofId];
    }
    ...
}
...
joint->setJointFrame(&motionMatrix[jointDatum.jointOffset], jointAxis, relativeQuats[linkID], jointDatum.nbDof);
...
if(immediateMode)
{
    if(totalDof != data.getDofs())
    {
        data.resizeJointData(totalDof);
    }
    data.setDofs(totalDof);
}
```

- The dofs follow the motions only (`configureJointDofs()`, `physx/source/lowleveldynamics/include/DyFeatherstoneArticulationJointData.h:77`).
- `ArticulationData::resizeJointData()` (`DyFeatherstoneArticulation.cpp:149-176`) allocates 15 new arrays without freeing the previous ones, and zeroes six of them (170-175: accelerations, velocities, positions, forces, target positions, target velocities). The motion matrices (165) are not initialized. The arrays made when the articulation is created have one spare dof (`setupDofs()`, 216: `resizeJointData(totalDofs + 1)`), the arrays made here have none (3241), so a growth of one dof from the created layout stays in bounds; every growth in the program below writes past the end (C: 3 dofs into an array of 2; D, E and H: 4 into an array of 3, and in H's later cycles 4 into an array of 2). `setJointFrame()` also writes into the old motion-matrix array, whose pointer is taken before the loop (3177).
- `ArticulationJointCore::setJointFrame()` (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:140-153`) recomputes the motion matrix only if `jCalcUpdateFrames` is set. Of its own member functions only `init()` (116) and `setParentPose()` / `setChildPose()` (243-244) set it, not `setJointType()` (90) or `setMotion()` (245). Outside the struct it is set, for example, when an articulation is created in immediate mode (`physx/source/immediatemode/src/NpImmediateMode.cpp:883`) and when one is added to a scene (`physx/source/physx/src/NpScene.cpp:1323`), but not on a type or motion change.
- `immediate::PxSetJointData()` (`NpImmediateMode.cpp:1297-1370`): a pose change (1307-1318), a type change (1322-1326), a motion change (1342-1346) and a target change (1349-1360) only set `mJCalcDirty`; friction is copied without it (1328-1329, under the comment "do we need to recompute jcalc for these?"), and so are limits, drives, maximum velocity and `jointPos` / `jointVel` (1333-1339, "we don't need to recompute jcalc for these") and armature (1363-1366). The comment at 1321 says the joint type is read in `computeMotionMatrix()`, called from `setJointFrame()`, but nothing marks the frame. The first `PxComputeUnconstrainedVelocities()` (1127-1131) or TGS version (1153-1157) after such a change clears `mJCalcDirty` and calls `jcalc<true>()`.
- Link poses are rebuilt from the joint positions and the motion matrix at every step: `propagateLinksDown()` for PGS (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1813-1884`, called at 2109) and `propagateTransform()` for TGS (`DyFeatherstoneArticulation.cpp:1354`, called at 956). For a spherical joint both integrate the link's rotation instead (`DyFeatherstoneForwardDynamic.cpp:1971`, `DyFeatherstoneArticulation.cpp:1427`).
- The scene path, for comparison: `Sc::ArticulationJointCore::setTargetP()` / `setTargetV()` write the low level at once (`physx/source/simulationcontroller/src/ScArticulationJointCore.cpp:86-146`; the comment says this has to happen immediately because the cache API reads the low-level articulation), and `setJointType()` / `setMotion()` refuse while the articulation is in a scene (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-84`, `158-164`). Removing an articulation copies the positions and velocities into the joint cores (`NpScene.cpp:1849`, `ScArticulationSim.cpp:332-333`). Adding it marks every joint frame (`NpScene.cpp:1323`), loads the positions, velocities and drive targets of every dof from the joint cores (`Sc::ArticulationSim::initializeConfiguration()`, `physx/source/simulationcontroller/src/ScArticulationSim.cpp:273-276`), and places the links from the joint positions (`NpScene.cpp:1383`, `ScArticulationSim.cpp:302`).

## Fix

A suggestion (2 files, +185 / -37 lines). Every dof's state follows its (link, axis) through a change of the layout, and the joint cores hold every drive target.

- `immArticulation::applyJointDataChanges()` takes the place of the `jcalc<true>()` calls. When the unlocked axes of a joint differ from the current dof layout, it records the old dof of every (link, axis) and copies the positions, velocities and forces. It then lays the dofs out with the existing `ArticulationData::setupDofs()` and copies the values back by (link, axis); an axis that gets a dof starts at 0. Through a remove and add, a scene keeps the positions and velocities, and the drive targets the joint cores hold (those set with `setDriveTarget()` / `setDriveVelocity()`); here the forces and the drive targets written through a cache are kept as well. As a scene does when it adds an articulation, it loads the drive targets from the joint cores, marks every joint frame and runs `jcalc<true>()`. A scene then places every link from the joint positions. The fix places only the link of each joint whose unlocked axes changed that way (with `teleportLinks()`), and the links behind it move with it. This drops the link's rotation about an axis that got locked and, for a spherical joint, a rotation it held about an axis that got unlocked, whose new dof starts at 0. Every other link keeps its pose relative to its parent: a 2-dof spherical joint's link can hold a rotation about its locked axis that its joint positions do not show (see the report about a spherical joint with a locked axis, [spherical-joint-locked-axis-turn-dropped](../spherical-joint-locked-axis-turn-dropped/)), and a change to another joint must not drop it.
- `PxSetJointData()` writes a changed drive target into the low-level arrays at once, like `Sc::ArticulationJointCore::setTargetP()` / `setTargetV()`. A target change no longer schedules `jcalc<true>()`.
- `PxApplyArticulationCache()` also writes the drive targets it applies into the joint cores, so `PxGetJointData()` returns them and `PxSetJointData()` can change them. A joint-data struct read before such a cache write and passed to `PxSetJointData()` afterwards now sets the target back to the value it holds; read the joint data again after writing targets through a cache.
- `immArticulation::complete()` loads the drive targets once when the articulation is created, and `jcalc()` no longer has an immediate-mode branch.
- `resizeJointData()` frees the arrays it replaces.
- The dof of an axis is looked up through `dofIds`, not through `invDofIds`, whose entry for an axis locked after an earlier layout is stale (#506). The fix does not depend on the fix for #506.

The scene path is not affected: the removed branch only ran in immediate mode, and a scene sets up its arrays once per insertion, where the frees in `resizeJointData()` only see NULL. There is no cost per step when nothing changed.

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

The program (full source below) uses fixed-base chains along X: link k at (k, 0, 0), joint k at (k - 0.5, 0, 0), every drive target 0, 1/60 s steps without contacts. Every case compares with an articulation built with the final structure from the start, or with values it wrote itself, and first checks its own setup (a case whose setup did not take prints SETUP-INVALID). The exit code is the number of failed cases.

- **C**: drive targets set in the same `PxSetJointData()` call as a dof growth (revolute -> spherical, 1 -> 3 dofs).
- **D**: after that growth, 30 steps under gravity, compared with a chain built spherical (PGS). **D2**: the same through the TGS entry points.
- **E**: the position, velocity, force and drive target of the joint behind a dof growth. **E2**: the same for a dof shrink (spherical -> revolute, 3 -> 1 dofs).
- **F1**: a revolute joint moved from twist to swing2 (one dof before and after): where swing2 starts. **F2**: after that change, 30 steps under gravity, compared with a joint built on swing2. F2 shows item 2 without undefined behaviour: the dof total does not change.
- **G**: a drive target written through `PxApplyArticulationCache()`, then a `PxSetJointData()` change of another joint's target.
- **H**: 10 cycles of revolute -> spherical -> revolute on the first joint, counting the allocations alive.
- **I**: a spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), compared with a joint built with twist and swing2 (PGS). **J**: the same through the TGS entry points.
- **K**: a drive target written through `PxApplyArticulationCache()`, read with `PxGetJointData()`, and set back to 0 with `PxSetJointData()`.
- **L**: joint 2, spherical with twist locked, turned +90 degrees about swing1, +90 about swing2 and -90 about swing1, one second each, which leaves its link turned about 1.5 rad about twist while its joint positions read about 0; then joint 1 turns about 0.3 rad about twist and moves from twist to swing2. Link 1 must be placed from its new joint position (swing2 at 0, as in F1), and link 2 must move with it: joint 2 did not change, so link 2 keeps its pose relative to link 1, including the turn about twist.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| C | the targets read 0 / 0 / 0 rad | 0.11 / 0.22 / 0.33 rad |
| D, D2 | the chain does not move; its second link ends 0.82 m (PGS) and 0.81 m (TGS) from the chain built spherical | same as the chain built spherical |
| E, E2 | joint 2 reads 0 rad, 0 rad/s, 0 N m, 0 rad (the chain built that way: 0.51 rad, 0.74 and 0.72 rad/s, 1.5 N m, 0.25 rad) | same as the chain built that way |
| F1 | swing2 starts at 0.3 rad, the old twist position | 0 rad |
| F2 | the link does not move; it ends 0.22 m from the joint built on swing2 | same as the joint built on swing2 |
| G | the cache-written target 0.4 rad reads 0 after one step; the new 0.2 rad target reads 0 until then | 0.4 rad and 0.2 rad |
| H | 240 more allocations alive after 16 changes of the dof total | no growth |
| I, J | the link keeps the 0.4 rad rotation about the locked axis and ends 0.199 m from the joint built without it | same as the joint built without it |
| K | `PxGetJointData()` returns 0 instead of 0.4 rad; setting 0 leaves the target at 0.4 rad | returns 0.4 rad; the target becomes 0 |
| L | link 1 stays turned 0.29 rad from the root | link 1 is placed at 0 rad, and link 2 moves with it, keeping its pose relative to link 1 |

The cases that change the dof total (C, D, D2, E, E2, H) read motion matrices that nothing initialized after the reallocation, and C, D, D2, E and H also write past the end of the old arrays (item 1), so with PhysX 5.9.0 their numbers can change from run to run; in the batch below, D, D2 and E2 did. We ran the program 200 times on each build, each run in its own process with all cases in it, and counted per case how many different outputs there were and how the case ended. Every run fails or passes the same cases:

```
PhysX 5.9.0
C:                     1 different output(s) in 200 runs; FAIL in 200
D:                     2 different output(s) in 200 runs; FAIL in 200
D2:                    3 different output(s) in 200 runs; FAIL in 200
E:                     1 different output(s) in 200 runs; FAIL in 200
E2:                    6 different output(s) in 200 runs; FAIL in 200
F1:                    1 different output(s) in 200 runs; FAIL in 200
F2:                    1 different output(s) in 200 runs; FAIL in 200
G:                     1 different output(s) in 200 runs; FAIL in 200
H:                     1 different output(s) in 200 runs; FAIL in 200
I:                     1 different output(s) in 200 runs; FAIL in 200
J:                     1 different output(s) in 200 runs; FAIL in 200
K:                     1 different output(s) in 200 runs; FAIL in 200
L:                     1 different output(s) in 200 runs; FAIL in 200

main (da950a3)
C:                     1 different output(s) in 200 runs; FAIL in 200
D:                     2 different output(s) in 200 runs; FAIL in 200
D2:                    3 different output(s) in 200 runs; FAIL in 200
E:                     1 different output(s) in 200 runs; FAIL in 200
E2:                    4 different output(s) in 200 runs; FAIL in 200
F1:                    1 different output(s) in 200 runs; FAIL in 200
F2:                    1 different output(s) in 200 runs; FAIL in 200
G:                     1 different output(s) in 200 runs; FAIL in 200
H:                     1 different output(s) in 200 runs; FAIL in 200
I:                     1 different output(s) in 200 runs; FAIL in 200
J:                     1 different output(s) in 200 runs; FAIL in 200
K:                     1 different output(s) in 200 runs; FAIL in 200
L:                     1 different output(s) in 200 runs; FAIL in 200

With the fix
C:                     1 different output(s) in 200 runs; PASS in 200
D:                     1 different output(s) in 200 runs; PASS in 200
D2:                    1 different output(s) in 200 runs; PASS in 200
E:                     1 different output(s) in 200 runs; PASS in 200
E2:                    1 different output(s) in 200 runs; PASS in 200
F1:                    1 different output(s) in 200 runs; PASS in 200
F2:                    1 different output(s) in 200 runs; PASS in 200
G:                     1 different output(s) in 200 runs; PASS in 200
H:                     1 different output(s) in 200 runs; PASS in 200
I:                     1 different output(s) in 200 runs; PASS in 200
J:                     1 different output(s) in 200 runs; PASS in 200
K:                     1 different output(s) in 200 runs; PASS in 200
L:                     1 different output(s) in 200 runs; PASS in 200
```

<details>
<summary>Output with PhysX 5.9.0</summary>

```
C  revolute -> spherical (1 -> 3 dofs), with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData() call
  setup: drive target 0.1000 rad before the change (expected 0.1)
  drive targets after the change: 0.0000 / 0.0000 / 0.0000 rad (expected 0.11 / 0.22 / 0.33)
  => FAIL

D  (PGS) joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity, against a chain built spherical
  setup: the built chain moved link 2 by 0.8171 m (expected more than 0.05)
  link 2: changed chain (2.0000, 0.0000, 0.0000) m, built chain (1.7458, -0.7766, 0.0000) m; links 1 and 2 are 0.344229 m and 0.817128 m apart (expected below 0.0001)
  => FAIL

D2 (TGS) joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity, against a chain built spherical
  setup: the built chain moved link 2 by 0.8092 m (expected more than 0.05)
  link 2: changed chain (2.0000, 0.0000, 0.0000) m, built chain (1.7533, -0.7707, 0.0000) m; links 1 and 2 are 0.337784 m and 0.809199 m apart (expected below 0.0001)
  => FAIL

E  joint 1 revolute -> spherical (1 -> 3 dofs) while joint 2 holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad
  setup: the chain built with the final structure reads 0.5123 rad, 0.7361 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, 1.5, 0.25)
  changed chain: 0.0000 rad, 0.0000 rad/s, 0.0000 N m, 0.0000 rad (largest difference 1.500000, expected below 0.00001); link 2 is 0.253018 m from the built chain's (expected below 0.0001)
  => FAIL

E2 joint 1 spherical -> revolute (3 -> 1 dofs) while joint 2 holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad
  setup: the chain built with the final structure reads 0.5120 rad, 0.7182 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, 1.5, 0.25)
  changed chain: 0.0000 rad, 0.0000 rad/s, 0.0000 N m, 0.0000 rad (largest difference 1.500000, expected below 0.00001); link 2 is 0.253198 m from the built chain's (expected below 0.0001)
  => FAIL

F1 revolute joint moved from twist to swing2 (one dof before and after)
  setup: twist position 0.3000 rad before the change (expected 0.3)
  swing2 position after one step without gravity: 0.3000 rad (expected 0, as for every axis when immediate mode creates an articulation)
  => FAIL

F2 revolute joint moved from twist to swing2, then 30 steps under gravity, against a joint built on swing2
  setup: the joint built on swing2 moved its link 0.2175 m (expected more than 0.05)
  link: moved joint (1.0000, 0.0000, 0.0000) m, built joint (0.9527, -0.2123, 0.0000) m, 0.217506 m apart (expected below 0.0001)
  => FAIL

G  joint 1's drive target written through PxApplyArticulationCache(), then joint 2's target changed through PxSetJointData()
  setup: joint 1's target reads 0.4000 rad right after PxApplyArticulationCache() (expected 0.4)
  right after PxSetJointData() joint 2's target reads 0.0000 rad (expected 0.2); after one step joint 1 0.0000 rad (expected 0.4), joint 2 0.2000 rad (expected 0.2)
  => FAIL

H  10 cycles of revolute -> spherical -> revolute on joint 1 (20 changes of the dof total)
  setup: every change read back as the joint type it set (yes)
  allocations alive after cycle 2: 191, after cycle 10: 431 (expected equal)
  => FAIL

I  (PGS) spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), against a joint built with twist and swing2
  setup: the link is rotated 0.4000 rad before the change (expected 0.4)
  after 30 steps without gravity the link is rotated 0.4000 rad from the built joint's link and 0.198669 m away (expected below 0.0001 rad and 0.0001 m)
  => FAIL

J  (TGS) spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), against a joint built with twist and swing2
  setup: the link is rotated 0.4000 rad before the change (expected 0.4)
  after 30 steps without gravity the link is rotated 0.4000 rad from the built joint's link and 0.198669 m away (expected below 0.0001 rad and 0.0001 m)
  => FAIL

K  a drive target written through PxApplyArticulationCache(), read with PxGetJointData() and set back to 0 with PxSetJointData()
  setup: the target reads 0.4000 rad through the cache (expected 0.4)
  PxGetJointData() returns 0.0000 rad (expected 0.4); after setting 0 and one step the target reads 0.4000 rad (expected 0)
  => FAIL

L  joint 2, spherical with twist locked, holds a turn about twist; then joint 1, turned about twist, moves from twist to swing2
  setup: link 1 is turned 0.2924 rad from the root (expected about 0.3)
  setup: link 2 is turned 1.5081 rad from link 1, 1.5061 rad of it about twist (expected more than 1); joint 2's swing positions read 0.0001 and 0.0952 rad
  after the change and one step without gravity:
    link 1 is turned 0.292446 rad from the root (expected below 0.0001: it is placed from its new joint position, swing2 at 0, as in F1)
    link 2 turned 0.000000 rad and moved 0.000000 m relative to link 1 (expected below 0.0001: its joint did not change)
  => FAIL

0/13 cases passed
```

</details>

<details>
<summary>Output with the fix</summary>

```
C  revolute -> spherical (1 -> 3 dofs), with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData() call
  setup: drive target 0.1000 rad before the change (expected 0.1)
  drive targets after the change: 0.1100 / 0.2200 / 0.3300 rad (expected 0.11 / 0.22 / 0.33)
  => PASS

D  (PGS) joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity, against a chain built spherical
  setup: the built chain moved link 2 by 0.8171 m (expected more than 0.05)
  link 2: changed chain (1.7458, -0.7766, 0.0000) m, built chain (1.7458, -0.7766, 0.0000) m; links 1 and 2 are 0.000000 m and 0.000000 m apart (expected below 0.0001)
  => PASS

D2 (TGS) joint 1 revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity, against a chain built spherical
  setup: the built chain moved link 2 by 0.8092 m (expected more than 0.05)
  link 2: changed chain (1.7533, -0.7707, 0.0000) m, built chain (1.7533, -0.7707, 0.0000) m; links 1 and 2 are 0.000000 m and 0.000000 m apart (expected below 0.0001)
  => PASS

E  joint 1 revolute -> spherical (1 -> 3 dofs) while joint 2 holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad
  setup: the chain built with the final structure reads 0.5123 rad, 0.7361 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, 1.5, 0.25)
  changed chain: 0.5123 rad, 0.7361 rad/s, 1.5000 N m, 0.2500 rad (largest difference 0.000000, expected below 0.00001); link 2 is 0.000000 m from the built chain's (expected below 0.0001)
  => PASS

E2 joint 1 spherical -> revolute (3 -> 1 dofs) while joint 2 holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad
  setup: the chain built with the final structure reads 0.5120 rad, 0.7182 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, 1.5, 0.25)
  changed chain: 0.5120 rad, 0.7182 rad/s, 1.5000 N m, 0.2500 rad (largest difference 0.000000, expected below 0.00001); link 2 is 0.000000 m from the built chain's (expected below 0.0001)
  => PASS

F1 revolute joint moved from twist to swing2 (one dof before and after)
  setup: twist position 0.3000 rad before the change (expected 0.3)
  swing2 position after one step without gravity: 0.0000 rad (expected 0, as for every axis when immediate mode creates an articulation)
  => PASS

F2 revolute joint moved from twist to swing2, then 30 steps under gravity, against a joint built on swing2
  setup: the joint built on swing2 moved its link 0.2175 m (expected more than 0.05)
  link: moved joint (0.9527, -0.2123, 0.0000) m, built joint (0.9527, -0.2123, 0.0000) m, 0.000000 m apart (expected below 0.0001)
  => PASS

G  joint 1's drive target written through PxApplyArticulationCache(), then joint 2's target changed through PxSetJointData()
  setup: joint 1's target reads 0.4000 rad right after PxApplyArticulationCache() (expected 0.4)
  right after PxSetJointData() joint 2's target reads 0.2000 rad (expected 0.2); after one step joint 1 0.4000 rad (expected 0.4), joint 2 0.2000 rad (expected 0.2)
  => PASS

H  10 cycles of revolute -> spherical -> revolute on joint 1 (20 changes of the dof total)
  setup: every change read back as the joint type it set (yes)
  allocations alive after cycle 2: 56, after cycle 10: 56 (expected equal)
  => PASS

I  (PGS) spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), against a joint built with twist and swing2
  setup: the link is rotated 0.4000 rad before the change (expected 0.4)
  after 30 steps without gravity the link is rotated 0.0000 rad from the built joint's link and 0.000000 m away (expected below 0.0001 rad and 0.0001 m)
  => PASS

J  (TGS) spherical joint at 0.4 rad about swing1, then swing1 locked (3 -> 2 dofs), against a joint built with twist and swing2
  setup: the link is rotated 0.4000 rad before the change (expected 0.4)
  after 30 steps without gravity the link is rotated 0.0000 rad from the built joint's link and 0.000000 m away (expected below 0.0001 rad and 0.0001 m)
  => PASS

K  a drive target written through PxApplyArticulationCache(), read with PxGetJointData() and set back to 0 with PxSetJointData()
  setup: the target reads 0.4000 rad through the cache (expected 0.4)
  PxGetJointData() returns 0.4000 rad (expected 0.4); after setting 0 and one step the target reads 0.0000 rad (expected 0)
  => PASS

L  joint 2, spherical with twist locked, holds a turn about twist; then joint 1, turned about twist, moves from twist to swing2
  setup: link 1 is turned 0.2924 rad from the root (expected about 0.3)
  setup: link 2 is turned 1.5081 rad from link 1, 1.5061 rad of it about twist (expected more than 1); joint 2's swing positions read 0.0001 and 0.0952 rad
  after the change and one step without gravity:
    link 1 is turned 0.000000 rad from the root (expected below 0.0001: it is placed from its new joint position, swing2 at 0, as in F1)
    link 2 turned 0.000000 rad and moved 0.000000 m relative to link 1 (expected below 0.0001: its joint did not change)
  => PASS

13/13 cases passed
```

</details>

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name; without arguments all cases run.

<details>
<summary>Source</summary>

```cpp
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
```

</details>

## Notes

- `PxArticulationJointDataRC::jointPos` / `jointVel` are applied neither when immediate mode creates an articulation nor by `PxSetJointData()`, which is also why an axis that gets a dof starts at 0. That is a separate problem; this fix does not change it.
- Immediate mode has no `cache.version` check, so a cache created before the dof total grows is too small afterwards. The scene path checks the version in debug and checked builds (`NpArticulationReducedCoordinate.cpp:156` and `194`). The fix does not change this either.
- The `immediateMode` template parameter of `jcalc()` has no effect after the change; it is kept to keep the diff small.
