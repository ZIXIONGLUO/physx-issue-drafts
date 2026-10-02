# Immediate-mode articulations: after PxSetJointData() changes the free axes of a joint, drive targets and joint state are lost and the motion matrices are not recomputed

## Summary

In immediate mode, `PxSetJointData()` only records a joint change. The next `PxComputeUnconstrainedVelocities()` (or the TGS version) applies it by calling `FeatherstoneArticulation::jcalc<true>()`. When the change alters the free axes of a joint (its type or its motions), the dof layout of the articulation changes, and `jcalc<true>()`:

1. writes the drive targets at the new dof offsets into the current joint arrays, and only afterwards reallocates the arrays when the dof total changed (`ArticulationData::resizeJointData()`). The new target arrays are zeroed, so the targets are lost; when the dof total grows, the writes go past the end of the old arrays.
2. does not recompute the motion matrices. `ArticulationJointCore::setJointFrame()` recomputes a joint's motion matrix only when `jCalcUpdateFrames` is set, and in immediate mode only a pose change sets it, not a type or motion change. After a reallocation the motion matrices are uninitialized memory; with the same dof total the joint keeps its old axis; the joints behind the changed one have moved offsets and are not recomputed either.
3. does not carry any per-dof state to the new layout. The reallocation zeroes the positions, velocities and forces of every joint; with the same dof total they stay at the old offsets. Revolute and prismatic link poses are rebuilt from the joint positions at every step, so changing one joint snaps the links of the other joints back to joint position 0.

Independently of layout changes:

4. On every joint change, `jcalc<true>()` rewrites the drive targets of all joints from the joint cores. A drive target written through `PxApplyArticulationCache()` is reverted by the next unrelated `PxSetJointData()` change, and a target changed through `PxSetJointData()` does not read back through `PxCopyInternalStateToArticulationCache()` until the next unconstrained-velocity computation.
5. `resizeJointData()` does not free the arrays it replaces: every change of the dof total leaks 15 allocations.

The scene path does not have these problems. `Sc::ArticulationJointCore::setTargetP()` / `setTargetV()` write into the low-level arrays at once, and a type or motion change is only allowed while the articulation is out of the scene; adding it back marks every joint frame and reloads the per-axis state from the joint cores.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows two cases of the reproduction program below, drawn from the link poses recorded at every step. Fixed base; every link is 1 m long and starts horizontal; joint 1 is a revolute joint about X (along the chain), joint 2 a revolute joint about Z.

- Row 1 (case D): `PxSetJointData()` makes joint 1 spherical, then gravity acts. Left (PhysX 5.9.0): the chain does not move at all. The grey chain behind it was built spherical from the start. Right (with the fix): the changed chain falls exactly like the grey one.
- Row 2 (case E with only a joint position and velocity): no gravity; joint 2 is at 0.5 rad and turns at 0.7 rad/s. Before step 31, `PxSetJointData()` makes joint 1 spherical. Left: joint 2 drops to 0 rad and 0 rad/s at once; its link snaps straight and stays there. Right: joint 2 keeps its angle and keeps turning.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program fails all nine cases in the same way (see Notes).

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

- `ArticulationData::resizeJointData()` (same file, 149-176) allocates 15 new arrays without freeing the previous ones, and zeroes six of them (170-175: accelerations, velocities, positions, forces, target positions, target velocities). The motion matrices (165) are not initialized.
- `ArticulationJointCore::setJointFrame()` (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:140-153`) recomputes the motion matrix only if `jCalcUpdateFrames` is set. Only `init()` (116) and `setParentPose()` / `setChildPose()` (243-244) set it; `setJointType()` (90) and `setMotion()` (245) do not.
- `immediate::PxSetJointData()` (`physx/source/immediatemode/src/NpImmediateMode.cpp:1297-1370`): a type change (1322-1326), a motion change (1342-1346) and a target change (1349-1360) only set `mJCalcDirty`. The comment at 1321 says the joint type is read in `computeMotionMatrix()`, called from `setJointFrame()`, but nothing marks the frame. `PxComputeUnconstrainedVelocities()` (1127-1131) and the TGS version (1153-1157) clear `mJCalcDirty` and call `jcalc<true>()`.
- `physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1813-1884` rebuilds prismatic and revolute link poses from the joint positions and the motion matrix at every step, so zeroed positions or an unset motion matrix move the links directly.
- The scene path, for comparison: `Sc::ArticulationJointCore::setTargetP()` / `setTargetV()` write the low level at once (`physx/source/simulationcontroller/src/ScArticulationJointCore.cpp:86-143`; the comment says this has to happen immediately because the cache API reads the low-level articulation), `setJointType()` / `setMotion()` refuse while the articulation is in a scene (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-84`, `158-164`), and adding an articulation marks every joint frame (`physx/source/physx/src/NpScene.cpp:1323`) and loads the positions, velocities and drive targets of every dof from the joint cores (`Sc::ArticulationSim::initializeConfiguration()`, `physx/source/simulationcontroller/src/ScArticulationSim.cpp:243`, `273-275`).

## Fix

A suggestion (2 files, +197 / -37 lines): apply immediate-mode joint changes the way a scene applies them.

- `PxSetJointData()` writes a changed drive target into the low-level arrays at once, like `Sc::ArticulationJointCore::setTargetP()` / `setTargetV()`, and marks the joint frame on a type change.
- Before each unconstrained-velocity computation, `immArticulation::applyJointDataChanges()` checks whether the free axes of any joint differ from the current dof layout. If they do, it saves the positions, velocities, forces and drive targets of every joint by (link, axis), lays the dofs out again with the existing `ArticulationData::setupDofs()`, and writes the saved values back by (link, axis). A newly freed axis starts from zero and takes its drive targets from the joint data, as it does for an articulation added to a scene. The accelerations restart from zero, every joint frame is marked, and `jcalc<true>()` runs.
- `immArticulation::complete()` loads the drive targets once when the articulation is created, and `jcalc()` no longer has an immediate-mode branch.
- `resizeJointData()` frees the arrays it replaces.
- The dof of an axis is looked up through `dofIds`, which `configureJointDofs()` writes for every free axis, not through `invDofIds`, whose entry for an axis locked after an earlier configuration is stale (#506). The fix does not depend on the fix for #506.

```diff
diff --git a/physx/source/immediatemode/src/NpImmediateMode.cpp b/physx/source/immediatemode/src/NpImmediateMode.cpp
index 829e6d4ed..ee6a46d6d 100644
--- a/physx/source/immediatemode/src/NpImmediateMode.cpp
+++ b/physx/source/immediatemode/src/NpImmediateMode.cpp
@@ -142,6 +142,8 @@ namespace
 						PxU32							addLink(const PxU32 parent, const PxArticulationLinkDataRC& data);
 			
 						void							complete();
+						// applies the joint changes recorded by PxSetJointData (see the definition)
+						void							applyJointDataChanges();
 
 						PxArray<Dy::ArticulationLink>		mLinks;
 						PxArray<PxsBodyCore>				mBodyCores;
@@ -979,6 +981,155 @@ PxU32 immArticulation::addLink(const PxU32 parentIndex, const PxArticulationLink
 	return index;
 }
 
+// Loads the drive targets of every dof from the joint cores into the low-level arrays (what Sc::ArticulationSim::initializeConfiguration()
+// does for an articulation added to a scene).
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
+// True when the free axes of some joint differ from the axes its dofs are laid out for. dofIds describe the layout the low-level arrays
+// follow until ArticulationData::setupDofs() runs again, and configureJointDofs() lists the free axes in axis order, so equal axis sets
+// mean an equal layout.
+static bool dofLayoutChanged(const ArticulationData& data)
+{
+	const ArticulationLink* links = data.getLinks();
+	const PxU32 linkCount = data.getLinkCount();
+	for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+	{
+		const ArticulationJointCore* joint = links[linkID].inboundJoint;
+		const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+		PxU32 laidOutAxes = 0;
+		for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+			laidOutAxes |= 1u << joint->dofIds[i];
+		PxU32 freeAxes = 0;
+		for(PxU32 axis = 0; axis < PxArticulationAxis::eCOUNT; ++axis)
+		{
+			if(joint->motion[axis] != PxArticulationMotion::eLOCKED)
+				freeAxes |= 1u << axis;
+		}
+		if(laidOutAxes != freeAxes)
+			return true;
+	}
+	return false;
+}
+
+namespace
+{
+	// Values of per-dof arrays saved by (link, axis) while the arrays follow the old dof layout, and written back by (link, axis) once
+	// the dofs are laid out again.
+	class JointAxisValues
+	{
+	public:
+		JointAxisValues() : mSlots(0) {}
+
+		void save(const ArticulationData& data, const PxReal* const* perDofArrays, PxU32 nbArrays)
+		{
+			const PxU32 linkCount = data.getLinkCount();
+			mSlots = linkCount * PxArticulationAxis::eCOUNT;
+			mValues.clear();
+			mValues.resize(mSlots * nbArrays, 0.0f);
+			mHadDof.clear();
+			mHadDof.resize(mSlots, 0);
+
+			const ArticulationLink* links = data.getLinks();
+			for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+			{
+				const ArticulationJointCore* joint = links[linkID].inboundJoint;
+				const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+				for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+				{
+					const PxU32 slot = linkID * PxArticulationAxis::eCOUNT + joint->dofIds[i];
+					for(PxU32 which = 0; which < nbArrays; ++which)
+						mValues[which * mSlots + slot] = perDofArrays[which][jointDatum.jointOffset + i];
+					mHadDof[slot] = 1;
+				}
+			}
+		}
+
+		// An axis that had no dof when the values were saved is set to 0 if zeroNewAxes is true, and keeps its value otherwise.
+		void restore(const ArticulationData& data, PxU32 which, PxReal* perDof, bool zeroNewAxes) const
+		{
+			const PxU32 linkCount = data.getLinkCount();
+			const ArticulationLink* links = data.getLinks();
+			for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+			{
+				const ArticulationJointCore* joint = links[linkID].inboundJoint;
+				const ArticulationJointCoreData& jointDatum = data.getJointData(linkID);
+				for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
+				{
+					const PxU32 slot = linkID * PxArticulationAxis::eCOUNT + joint->dofIds[i];
+					if(mHadDof[slot])
+						perDof[jointDatum.jointOffset + i] = mValues[which * mSlots + slot];
+					else if(zeroNewAxes)
+						perDof[jointDatum.jointOffset + i] = 0.0f;
+				}
+			}
+		}
+
+	private:
+		PxArray<PxReal>	mValues;	// [which * mSlots + link * PxArticulationAxis::eCOUNT + axis]
+		PxArray<PxU8>	mHadDof;	// [link * PxArticulationAxis::eCOUNT + axis]
+		PxU32			mSlots;
+	};
+}
+
+// Applies the joint changes recorded by PxSetJointData(). Drive targets are already in the low-level arrays (PxSetJointData() writes them
+// at once); what is left is the dof layout and the joint frames. When the free axes of any joint changed, the dof layout of the whole
+// articulation changes: the offsets of the joints behind it move, and ArticulationData::setupDofs() reallocates the arrays when the total
+// changes. The per-dof state of every joint is therefore carried across by (link, axis): positions, velocities, forces and drive targets.
+// A newly freed axis starts from zero and takes its drive targets from the joint data, the accelerations restart from zero, and every
+// joint frame is recomputed, because the motion matrices are stored at the dof offsets.
+void immArticulation::applyJointDataChanges()
+{
+	ArticulationData& data = mArticulationData;
+	const bool layoutChanged = dofLayoutChanged(data);
+
+	JointAxisValues saved;
+	if(layoutChanged)
+	{
+		const PxReal* const perDof[5] = { data.getJointPositions(), data.getJointVelocities(), data.getJointForces(),
+										  data.getJointTargetPositions(), data.getJointTargetVelocities() };
+		saved.save(data, perDof, 5);
+	}
+
+	// counts the dofs, reallocates the arrays when the total changed and lays every joint out again (also when a motion only switched
+	// between free and limited: the layout stays, the limit mask changes)
+	data.setupDofs();
+
+	if(layoutChanged)
+	{
+		saved.restore(data, 0, data.getJointPositions(), true);
+		saved.restore(data, 1, data.getJointVelocities(), true);
+		saved.restore(data, 2, data.getJointForces(), true);
+		loadDriveTargetsFromCores(data);
+		saved.restore(data, 3, data.getJointTargetPositions(), false);
+		saved.restore(data, 4, data.getJointTargetVelocities(), false);
+
+		PxMemZero(data.getJointAccelerations(), sizeof(PxReal) * data.getDofs());
+		const PxU32 linkCount = data.getLinkCount();
+		for(PxU32 linkID = 1; linkID < linkCount; ++linkID)
+			data.getLinks()[linkID].inboundJoint->jCalcUpdateFrames = true;
+		data.setDataDirty(true);
+	}
+
+	jcalc<true>(data);
+}
+
 void immArticulation::complete()
 {
 	// Based on Sc::ArticulationSim::checkResize()
@@ -989,6 +1140,7 @@ void immArticulation::complete()
 
 	const PxU32 linkSize = mLinks.size();
 	setupLinks(linkSize, const_cast<ArticulationLink*>(mLinks.begin()));
+	loadDriveTargetsFromCores(mArticulationData);
 	jcalc<true>(mArticulationData);
 	mJCalcDirty = false;
 	initPathToRoot();
@@ -1127,7 +1279,7 @@ void immediate::PxComputeUnconstrainedVelocities(PxArticulationHandle articulati
 	if(immArt->mJCalcDirty)
 	{
 		immArt->mJCalcDirty = false;
-		immArt->jcalc<true>(immArt->mArticulationData);
+		immArt->applyJointDataChanges();
 	}
 	immArt->immComputeUnconstrainedVelocitiesPGS(dt, gravity, invLengthScale);
 }
@@ -1153,7 +1305,7 @@ void immediate::PxComputeUnconstrainedVelocitiesTGS(PxArticulationHandle articul
 	if(immArt->mJCalcDirty)
 	{
 		immArt->mJCalcDirty = false;
-		immArt->jcalc<true>(immArt->mArticulationData);
+		immArt->applyJointDataChanges();
 	}
 	immArt->immComputeUnconstrainedVelocitiesTGS(dt, totalDt, invDt, invTotalDt, gravity, invLengthScale);
 }
@@ -1292,6 +1444,22 @@ static bool samePoses(const PxTransform& pose0, const PxTransform& pose1)
 	return (pose0.p == pose1.p) && (pose0.q == pose1.q);
 }
 
+// Writes the value of one joint axis into a per-dof array, in the dof layout the arrays follow now; does nothing if the axis has no dof
+// there. The dof is looked up through dofIds, which configureJointDofs() writes for every free axis, rather than through invDofIds, whose
+// entry for an axis locked after an earlier configuration is stale (issue #506).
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
@@ -1322,6 +1490,7 @@ bool immediate::PxSetJointData(const PxArticulationLinkHandle& link, const PxArt
 	if(core.jointType!=PxU8(data.type))
 	{
 		core.setJointType(data.type);
+		core.jCalcUpdateFrames = true;	// setJointType() does not mark the frame, but computeMotionMatrix() depends on the joint type
 		immArt->mJCalcDirty = true;
 	}
 
@@ -1345,18 +1514,19 @@ bool immediate::PxSetJointData(const PxArticulationLinkHandle& link, const PxArt
 			immArt->mJCalcDirty = true;
 		}
 
-		// PT: targetP read by jcalc
+		// Drive targets go into the low-level arrays at once, as Sc::ArticulationJointCore::setTargetP() / setTargetV() do for a scene:
+		// PxCopyInternalStateToArticulationCache() reads them back right away, and a target written through PxApplyArticulationCache()
+		// for another axis is no longer overwritten by the next jcalc. An axis without a dof takes the joint core's value when it gets one.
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
index b82d8431c..258d5ccb5 100644
--- a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
+++ b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
@@ -148,6 +148,24 @@ namespace Dy
 
 	void ArticulationData::resizeJointData(const PxU32 dofs)
 	{
+		// A live articulation is resized whenever its dof total changes (immediate mode, after PxSetJointData() changed the free axes of a
+		// joint): free the arrays this replaces instead of leaking them. PX_FREE ignores NULL, so the first allocation is unaffected.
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
@@ -3171,6 +3189,9 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 	template<bool immediateMode>
 	void FeatherstoneArticulation::jcalc(ArticulationData& data)
 	{
+		// immediateMode no longer changes anything here. Immediate mode lays the dofs out and loads the drive targets in
+		// immArticulation::complete() and immArticulation::applyJointDataChanges() (NpImmediateMode.cpp), where the per-dof state of every
+		// joint is carried across a change of the dof layout; this function computes the joint frames on both paths.
 		const ArticulationLink* PX_RESTRICT links = data.getLinks();
 		ArticulationJointCoreData* PX_RESTRICT jointData = data.getJointData();
 		PxQuat* PX_RESTRICT relativeQuats = data.getRelativeQuat();
@@ -3178,8 +3199,6 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 
 		const PxU32 linkCount = data.getLinkCount();
 
-		PxU32 totalDof = 0;
-
 		for (PxU32 linkID = 1; linkID < linkCount; ++linkID)
 		{
 			const ArticulationLink& link = links[linkID];
@@ -3188,26 +3207,6 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 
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
@@ -3233,15 +3232,6 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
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

The program (full source below) uses fixed-base chains along X: link k at (k, 0, 0), joint k at (k - 0.5, 0, 0), every drive target 0, 1/60 s steps without contacts. Every case compares against an articulation built with the final structure from the start, or against values it wrote itself, and first reads back its own setup (a case whose setup did not take prints SETUP-INVALID). The exit code is the number of failed cases.

- **C**: drive targets set in the same `PxSetJointData()` call as a dof growth (revolute -> spherical, 1 -> 3 dofs).
- **D**: after that growth, 30 steps under gravity, compared with a chain built spherical (PGS). **D2**: the same through the TGS entry points.
- **E**: the position, velocity, force and drive target of the joint behind a dof growth. **E2**: the same for a dof shrink (spherical -> revolute, 3 -> 1 dofs).
- **F1**: a revolute joint moved from twist to swing2 (one dof before and after): where swing2 starts. **F2**: after that change, 30 steps under gravity, compared with a joint built on swing2.
- **G**: a drive target written through `PxApplyArticulationCache()`, then a `PxSetJointData()` change of another joint's target.
- **H**: 10 cycles of revolute -> spherical -> revolute on the first joint, counting the live allocations.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| C | the targets read 0 / 0 / 0 rad | 0.11 / 0.22 / 0.33 rad |
| D, D2 | the chain does not move; its second link ends 0.82 m (PGS) and 0.81 m (TGS) from the chain built spherical | same as the chain built spherical |
| E, E2 | joint 2 reads 0 rad, 0 rad/s, 0 N m, 0 rad (the chain built that way: 0.51 rad, 0.74 and 0.72 rad/s, 1.5 N m, 0.25 rad) | same as the chain built that way |
| F1 | swing2 starts at 0.3 rad, the old twist position | 0 rad |
| F2 | the link does not move; it ends 0.22 m from the joint built on swing2 | same as the joint built on swing2 |
| G | the cache-written target 0.4 rad reads 0 after one step; the new 0.2 rad target reads 0 until then | 0.4 rad and 0.2 rad |
| H | 240 more live allocations after 16 changes of the dof total | no growth |

Output with PhysX 5.9.0:

```
[FAIL] C revolute -> spherical (1 -> 3 dofs) with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData call: setup check 0.1000 rad with one dof (expected 0.1); drive targets after the change 0.0000 / 0.0000 / 0.0000 rad (expected 0.11 / 0.22 / 0.33)
[FAIL] D (PGS) first joint revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity: setup check the chain built spherical moved its second link 0.8171 m (expected more than 0.05); the changed chain's links are 0.344229 m and 0.817128 m from the built chain's (expected below 0.0001); second link changed (2.0000, 0.0000, 0.0000) m, built (1.7458, -0.7766, 0.0000) m
[FAIL] D2 (TGS) first joint revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity: setup check the chain built spherical moved its second link 0.8092 m (expected more than 0.05); the changed chain's links are 0.337784 m and 0.809199 m from the built chain's (expected below 0.0001); second link changed (2.0000, 0.0000, 0.0000) m, built (1.7533, -0.7707, 0.0000) m
[FAIL] E first joint revolute -> spherical (1 -> 3 dofs) while the second joint holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad: setup check the chain built with the final structure reads 0.5123 rad, 0.7361 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, exactly 1.5, exactly 0.25); the changed chain reads 0.0000 rad, 0.0000 rad/s, 0.0000 N m, 0.0000 rad (largest difference 1.500000, expected below 0.00001), its second link is 0.253018 m from the built chain's (expected below 0.0001)
[FAIL] E2 first joint spherical -> revolute (3 -> 1 dofs) while the second joint holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad: setup check the chain built with the final structure reads 0.5120 rad, 0.7182 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, exactly 1.5, exactly 0.25); the changed chain reads 0.0000 rad, 0.0000 rad/s, 0.0000 N m, 0.0000 rad (largest difference 1.500000, expected below 0.00001), its second link is 0.253198 m from the built chain's (expected below 0.0001)
[FAIL] F1 revolute joint moved from twist to swing2 (one dof before and after): setup check twist position 0.3000 rad before the change (expected 0.3); swing2 position after one step without gravity 0.3000 rad (expected 0: a newly freed axis starts at zero, as it does for an articulation added to a scene)
[FAIL] F2 revolute joint moved from twist to swing2, then 30 steps under gravity: setup check the joint built on swing2 moved its link 0.2175 m (expected more than 0.05); the moved joint's link is 0.217506 m from it (expected below 0.0001); link of the moved joint (1.0000, 0.0000, 0.0000) m, of the built joint (0.9527, -0.2123, 0.0000) m
[FAIL] G drive targets: setup check the first joint's target 0.4000 rad right after PxApplyArticulationCache (expected 0.4); right after PxSetJointData changed the second joint's target, the second joint reads 0.0000 rad (expected 0.2) and the first 0.4000 rad (expected 0.4); after one step the first reads 0.0000 rad (expected 0.4) and the second 0.2000 rad (expected 0.2)
[FAIL] H 10 cycles of revolute -> spherical -> revolute on the first joint (20 changes of the dof total): live allocations after cycle 2: 237, after cycle 10: 477 (expected equal; the difference is 240 allocations over 16 changes)
0/9 cases passed
```

Output with the fix:

```
[PASS] C revolute -> spherical (1 -> 3 dofs) with drive targets 0.11 / 0.22 / 0.33 rad in the same PxSetJointData call: setup check 0.1000 rad with one dof (expected 0.1); drive targets after the change 0.1100 / 0.2200 / 0.3300 rad (expected 0.11 / 0.22 / 0.33)
[PASS] D (PGS) first joint revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity: setup check the chain built spherical moved its second link 0.8171 m (expected more than 0.05); the changed chain's links are 0.000000 m and 0.000000 m from the built chain's (expected below 0.0001); second link changed (1.7458, -0.7766, 0.0000) m, built (1.7458, -0.7766, 0.0000) m
[PASS] D2 (TGS) first joint revolute -> spherical (1 -> 3 dofs), then 30 steps under gravity: setup check the chain built spherical moved its second link 0.8092 m (expected more than 0.05); the changed chain's links are 0.000000 m and 0.000000 m from the built chain's (expected below 0.0001); second link changed (1.7533, -0.7707, 0.0000) m, built (1.7533, -0.7707, 0.0000) m
[PASS] E first joint revolute -> spherical (1 -> 3 dofs) while the second joint holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad: setup check the chain built with the final structure reads 0.5123 rad, 0.7361 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, exactly 1.5, exactly 0.25); the changed chain reads 0.5123 rad, 0.7361 rad/s, 1.5000 N m, 0.2500 rad (largest difference 0.000000, expected below 0.00001), its second link is 0.000000 m from the built chain's (expected below 0.0001)
[PASS] E2 first joint spherical -> revolute (3 -> 1 dofs) while the second joint holds position 0.5 rad, velocity 0.7 rad/s, force 1.5 N m, drive target 0.25 rad: setup check the chain built with the final structure reads 0.5120 rad, 0.7182 rad/s, 1.5000 N m, 0.2500 rad after one step (expected about 0.5, about 0.7, exactly 1.5, exactly 0.25); the changed chain reads 0.5120 rad, 0.7182 rad/s, 1.5000 N m, 0.2500 rad (largest difference 0.000000, expected below 0.00001), its second link is 0.000000 m from the built chain's (expected below 0.0001)
[PASS] F1 revolute joint moved from twist to swing2 (one dof before and after): setup check twist position 0.3000 rad before the change (expected 0.3); swing2 position after one step without gravity 0.0000 rad (expected 0: a newly freed axis starts at zero, as it does for an articulation added to a scene)
[PASS] F2 revolute joint moved from twist to swing2, then 30 steps under gravity: setup check the joint built on swing2 moved its link 0.2175 m (expected more than 0.05); the moved joint's link is 0.000000 m from it (expected below 0.0001); link of the moved joint (0.9527, -0.2123, 0.0000) m, of the built joint (0.9527, -0.2123, 0.0000) m
[PASS] G drive targets: setup check the first joint's target 0.4000 rad right after PxApplyArticulationCache (expected 0.4); right after PxSetJointData changed the second joint's target, the second joint reads 0.2000 rad (expected 0.2) and the first 0.4000 rad (expected 0.4); after one step the first reads 0.4000 rad (expected 0.4) and the second 0.2000 rad (expected 0.2)
[PASS] H 10 cycles of revolute -> spherical -> revolute on the first joint (20 changes of the dof total): live allocations after cycle 2: 102, after cycle 10: 102 (expected equal; the difference is 0 allocations over 16 changes)
9/9 cases passed
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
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
```

## Notes

- Case D does not always print the same numbers with PhysX 5.9.0, which fits the unset motion matrices (item 2). Of 200 runs of case D alone, 197 printed 0.344229 m and 0.817128 m, one printed 0.366463 m and 1.252897 m, and two printed NaN. With the fix, all 200 runs printed 0.000000 m. With the current `main`, all 200 runs printed 0.344229 m and 0.817128 m.
- With the current `main` the program prints the same as with PhysX 5.9.0, except case H: 238 and 478 live allocations instead of 237 and 477 (the same growth of 240).
- `PxArticulationJointDataRC::jointPos` / `jointVel` are not applied to the simulation by `PxSetJointData()` either. That is a separate problem; this fix does not change it.
- The `immediateMode` template parameter of `jcalc()` has no effect after the change; it is kept to keep the diff small.
- We build and test the CPU library only; the GPU code was not checked.
