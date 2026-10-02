# Immediate-mode articulations: joint positions and velocities given in the joint data never reach the simulation, and the cache calls ignore pending joint changes

## Summary

`PxArticulationJointDataRC` has `jointPos[]` and `jointVel[]`. `PxEndCreateArticulationRC()` and `PxSetJointData()` copy them into the joint cores, and nothing else happens with them: the simulation uses the per-dof arrays, and in immediate mode nothing loads the joint cores' positions and velocities into those. (A scene does, in `Sc::ArticulationSim::initializeConfiguration()`.) So:

- a joint created with a position or a velocity starts at position 0 and velocity 0. A revolute or prismatic joint's link is then moved to position 0 at the first step. A spherical joint's link keeps its pose, because spherical link poses are integrated rather than rebuilt from the positions, but the joint loses its velocity;
- a position or a velocity given later through `PxSetJointData()` is ignored;
- `PxGetJointData()` reports the value that was given, not the joint's.

The cache calls also miss changes. `PxCreateArticulationCache()`, `PxCopyInternalStateToArticulationCache()` and `PxApplyArticulationCache()` do not apply the joint changes that `PxSetJointData()` recorded; only `PxComputeUnconstrainedVelocities()` and its TGS version do. A cache created in between has the dof count from before those changes, and a position written through a cache places the links with the joint frames from before them. Finally, a cache created before a change of the dof layout is accepted after it without an error. When the layout has more dofs than the cache, the copy writes past the end of each per-dof array of the cache, into the next one (the last one, `jointTargetVelocities`, is followed by the root link data and then the end of the allocation), and an apply reads past them the same way. `PxArticulationCache::version` exists for this check, and the scene path uses it, but immediate mode neither sets it nor checks it.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows two cases. It is drawn from the link pose at every step (step 0: right after the creation), recorded by a separate program that includes the reproduction program below. Fixed base, no gravity; a revolute joint about z and a link 1 m long.

- Row 1 (case S1): the joint is created with a position of 0.5 rad and a velocity of 0.7 rad/s, and its link is placed at 0.5 rad. Left (PhysX 5.9.0): the joint reads 0 rad and 0 rad/s; at the first step the link snaps to 0 rad and never moves. Right (with the fix): the joint starts at 0.5 rad and turns at 0.7 rad/s, slowed a little by the default link damping.
- Row 2 (like case S2, with larger values so that the motion is easy to see): the joint is at rest at 0 rad. Before step 31, `PxSetJointData()` gives it a position of 1 rad and a velocity of -0.5 rad/s. Left: nothing happens. Right: from step 31 the joint is at 1 rad and turns back at 0.5 rad/s.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. The current `main` (`da950a3`) has the same code and fails the same cases.

The suggested fix builds on the one in the report about `PxSetJointData()` changes to the unlocked axes of a joint ([immediate-mode-set-joint-data-dof-layout-change](../immediate-mode-set-joint-data-dof-layout-change/)), because it also decides the positions and velocities across a change of the dof layout. The problems here do not depend on that one: with only that fix, the program below fails the same cases.

## Cause

Line numbers are at `517a0073`.

- `immArticulation::initJointCore()` (`physx/source/immediatemode/src/NpImmediateMode.cpp:904-905`) and `immediate::PxSetJointData()` (same file, 1338-1339) copy the positions and velocities into the joint core only, for example in `PxSetJointData()`:

  ```cpp
  core.jointPos[i] = data.jointPos[i];
  core.jointVel[i] = data.jointVel[i];
  ```

  `immArticulation::complete()` (982-997) lays the dofs out but does not load the positions and velocities into the per-dof arrays, which `resizeJointData()` has zeroed. `PxGetJointData()` reports `core.jointPos` / `core.jointVel` (1283-1284).
- In a scene, `Sc::ArticulationSim::initializeConfiguration()` loads them when the articulation is added (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:270-277`), and the scene then places the links from the joint positions (`physx/source/physx/src/NpScene.cpp:1383`). Removing an articulation saves them into the joint cores (`NpScene.cpp:1849`, `Sc::ArticulationSim::copyJointStatus()`, `ScArticulationSim.cpp:313-335`). `Sc::ArticulationJointCore::setJointPosition()` / `setJointVelocity()` write the joint core and the per-dof array at once (`physx/source/simulationcontroller/src/ScArticulationJointCore.cpp:158-184` and `210-232`; the comment says this has to happen immediately because the cache API reads the low-level articulation).
- `PxCreateArticulationCache()` (`NpImmediateMode.cpp:1087-1093`) calls `complete()` only, and `PxCopyInternalStateToArticulationCache()` / `PxApplyArticulationCache()` (1095-1106) go straight to `FeatherstoneArticulation::copyInternalStateToCache()` / `applyCache()`. The joint changes `PxSetJointData()` recorded (`mJCalcDirty`) are applied only in `PxComputeUnconstrainedVelocities()` (1127-1131) and the TGS version (1153-1157). `FeatherstoneArticulation::applyCacheToDest()`, which `applyCache()` calls, recomputes the joint frames before it places the links, but only if its own `mJcalcDirty` is set (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:389-394`, the comment says "the updateKinematic functions rely on updated joint frames"). In immediate mode that flag is set only by the constructor (`DyFeatherstoneArticulation.cpp:224`), so only the first cache write after the creation uses current frames.
- `PxArticulationCache::version` is documented as "the cache version used internally to check compatibility with the articulation, i.e. detect if the articulation configuration changed after the cache was created" (`physx/include/PxArticulationReducedCoordinate.h:383`). The scene path sets it (`physx/source/physx/src/NpArticulationReducedCoordinate.cpp:130`) and checks it, in debug and checked builds for the copy and apply calls (156, 194) and in every build for `computeLambda()` (320-322). Immediate mode does neither.
- The per-dof arrays of a cache follow each other in memory (`DyFeatherstoneArticulation.cpp:593-614`), and `copyInternalStateToCache()` copies the articulation's current dof count into each (`copyJointData()`, `physx/source/lowleveldynamics/include/DyFeatherstoneArticulation.h:880-883`), so a copy into a cache with fewer dofs overwrites the beginning of the next array.

## Fix

A suggestion (1 file, +88 / -32 lines), on top of the fix for the dof layout changes:

- `complete()` loads the position, velocity and drive targets of every dof from the joint cores, as `initializeConfiguration()` does in a scene.
- `PxSetJointData()` writes the position and velocity into the per-dof arrays at once, as `setJointPosition()` / `setJointVelocity()` do in a scene, and `PxGetJointData()` reports the current values. An axis without a dof keeps its values in the joint core.
- When the dof layout changes, the positions, velocities and forces of the axes that keep their dof are carried across as before. An axis that gets a dof starts from its joint core's position and velocity, which `PxSetJointData()` sets (0 unless the joint data gives others), and with no force. An axis that loses its dof is at 0 from then on, also in its joint core, so its last state does not come back when it is unlocked again. This differs on purpose from a scene, where a remove and add brings the last state of a locked axis back (`copyJointStatus()` saves only the axes with a dof, and `initializeConfiguration()` loads the joint core's old values): by the time the axis is unlocked again, its link has lost that rotation, and the old value would make the joint jump.
- The three cache calls first apply the joint changes `PxSetJointData()` recorded, with the same code as the unconstrained-velocity computation, as `applyCacheToDest()` updates the joint frames before it places the links.
- A counter of dof layout changes goes into `PxArticulationCache::version` when a cache is created. `PxCopyInternalStateToArticulationCache()` and `PxApplyArticulationCache()` refuse a cache from another layout with an error. The check is always on, like the one in `computeLambda()`, because any `PxSetJointData()` call can change the layout and a smaller cache is written past its arrays.

Effects on existing code:

- A cache has to be created again after a joint change that alters the dof layout, also when the dof count stays the same (case S3); before, a stale cache of the same size was used without an error.
- `PxCreateArticulationCache()` and `PxCopyInternalStateToArticulationCache()` are no longer read-only when `PxSetJointData()` recorded a change: they apply it. A change of the unlocked axes can reallocate the per-dof arrays, and a change of a joint frame or type recomputes the frames. So after `PxSetJointData()` recorded any change, do not call the three cache functions between `PxComputeUnconstrainedVelocities()` and `PxUpdateArticulationBodies()`: the solve and the update still use the arrays and frames of that step (`PxUpdateArticulationBodies()` reads, for example, the position-iteration joint velocities, `DyFeatherstoneForwardDynamic.cpp:2109`). Two threads must not use caches of the same articulation after such a call either.
- A joint-data struct that was not just read with `PxGetJointData()`, one kept from earlier or one filled by `initData()` (which sets `jointPos` and `jointVel` to 0, `PxImmediateMode.h:299-300`), now also sets the joint's position and velocity to the values it holds. Read the joint data with `PxGetJointData()`, change it, and pass it back, as the immediate-mode articulation snippet does (`physx/snippets/snippetimmediatearticulation/SnippetImmediateArticulation.cpp:2157-2168`).
- For a spherical joint, a position given in the joint data does not move its link. Its link pose is integrated, and the next step computes the positions from it. This is how `setJointPosition()` behaves in a scene without `updateKinematic()`; placing the link takes a cache write with `ePOSITION`, as in a scene. The fix does not place the links at creation, because that would move the links of an articulation built from link poses with joint positions left at 0.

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

The program (full source below) uses a fixed base and one link, 1 m long along x, with its joint at (0.5, 0, 0); no gravity; 1/60 s steps (PGS) without contacts. Cases with a setup check print SETUP-INVALID when the setup did not take, and the exit code is the number of failed cases.

- **S1**: a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s, its link placed at 0.5 rad. **S1s**: the same with a spherical joint (three dofs; the values are on eSWING2).
- **S2**: a revolute joint about z at rest at 0 rad, then given a position of 0.3 rad and a velocity of -0.4 rad/s through `PxSetJointData()`.
- **S3**: a revolute joint moved from x (eTWIST) to z (eSWING2) with an eSWING2 position of 0.3 rad in the same `PxSetJointData()` call.
- **S4**: a spherical joint turning at 2 rad/s about eSWING1; eSWING1 locked for one step, then unlocked again. This one passes with PhysX 5.9.0 too, which zeroes every joint when the dof count changes; it checks that the fix does not bring the old velocity back.
- **T**: the child frame of a joint turned 90 degrees about y through `PxSetJointData()`, then a position written through `PxApplyArticulationCache()`. The case writes once before the frame change, because the first cache write after the creation recomputes the frames anyway (see Cause).
- **U**: a cache created for a spherical joint (3 dofs), used after `PxSetJointData()` made it a revolute joint (1 dof) and a step; then a cache created for 1 dof, used after the joint was made spherical again and a step. Values of 7 in the cache show what each call wrote, including the first values of `jointForce` and `jointTargetPositions`, which follow `jointPosition` in memory.
- **U2**: a cache created for a spherical joint (3 dofs), used right after `PxSetJointData()` made it a revolute joint (1 dof), before any step. The fix applies the change first and then refuses the cache.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| S1 | the joint reads 0 rad and 0 rad/s, after one step the link has snapped to 0 rad, and `PxGetJointData()` reports 0.5 rad | 0.5 rad and 0.7 rad/s; 0.5117 rad after one step |
| S1s | the joint reads 0 rad and 0 rad/s; after one step the link is still at 0.5 rad but does not move | the same as S1 |
| S2 | the joint still reads 0 rad and 0 rad/s, and `PxGetJointData()` reports 0.3 rad | 0.3 rad and -0.4 rad/s; 0.2933 rad after one step |
| S3 | eSWING2 reads 0 rad | 0.3 rad, and the link is turned 0.3 rad |
| T | the link is not turned (0 rad about y) | turned -1.5708 rad about y |
| U | no error; the copies overwrite the caches, including the first values of `jointForce` and `jointTargetPositions` of the 1-dof cache | one error for each call; the caches keep their values and the link does not move |
| U2 | no error; the copy uses the old layout | one error; the cache keeps its values |

With PhysX 5.9.0, case U changes from run to run. After the reallocation for 3 -> 1 dofs nothing initializes the motion matrices (the problem of the report about the dof layout changes), and the apply with the stale cache places the link with them: run alone 100 times, it turned the link by 0 rad in 82 runs, by 0.005 to 3.14 rad in 7, and made it NaN in 11 (the counts change from batch to batch). With only the fix for the dof layout changes it turned it by 0.5 rad in all 100 runs. We ran the whole program 100 times on each build, each run in its own process with all cases in it:

```
PhysX 5.9.0
S1:                    1 different output(s) in 100 runs; FAIL in 100
S1s:                   1 different output(s) in 100 runs; FAIL in 100
S2:                    1 different output(s) in 100 runs; FAIL in 100
S3:                    1 different output(s) in 100 runs; FAIL in 100
S4:                    1 different output(s) in 100 runs; PASS in 100
T:                     1 different output(s) in 100 runs; FAIL in 100
U:                     7 different output(s) in 100 runs; FAIL in 100
U2:                    1 different output(s) in 100 runs; FAIL in 100

main (da950a3)
S1:                    1 different output(s) in 100 runs; FAIL in 100
S1s:                   1 different output(s) in 100 runs; FAIL in 100
S2:                    1 different output(s) in 100 runs; FAIL in 100
S3:                    1 different output(s) in 100 runs; FAIL in 100
S4:                    1 different output(s) in 100 runs; PASS in 100
T:                     1 different output(s) in 100 runs; FAIL in 100
U:                     9 different output(s) in 100 runs; FAIL in 100
U2:                    1 different output(s) in 100 runs; FAIL in 100

With only the fix for the dof layout changes
S1:                    1 different output(s) in 100 runs; FAIL in 100
S1s:                   1 different output(s) in 100 runs; FAIL in 100
S2:                    1 different output(s) in 100 runs; FAIL in 100
S3:                    1 different output(s) in 100 runs; FAIL in 100
S4:                    1 different output(s) in 100 runs; PASS in 100
T:                     1 different output(s) in 100 runs; FAIL in 100
U:                     1 different output(s) in 100 runs; FAIL in 100
U2:                    1 different output(s) in 100 runs; FAIL in 100

With the fix
S1:                    1 different output(s) in 100 runs; PASS in 100
S1s:                   1 different output(s) in 100 runs; PASS in 100
S2:                    1 different output(s) in 100 runs; PASS in 100
S3:                    1 different output(s) in 100 runs; PASS in 100
S4:                    1 different output(s) in 100 runs; PASS in 100
T:                     1 different output(s) in 100 runs; PASS in 100
U:                     1 different output(s) in 100 runs; PASS in 100
U2:                    1 different output(s) in 100 runs; PASS in 100
```

<details>
<summary>Output with PhysX 5.9.0 (one run)</summary>

```
S1  a revolute joint created with a position of 0.5 rad and a velocity of 0.7 rad/s about z (its link placed at 0.5 rad)
  setup: the link is placed at 0.5000 rad (expected 0.5)
  right after the creation the joint reads 0.0000 rad and 0.0000 rad/s (expected 0.5 and 0.7)
  after one step: 0.0000 rad (expected above 0.505: the 0.7 rad/s moved it), link turned 0.0000 rad, PxGetJointData() 0.5000 rad (expected both the same)
  => FAIL

S1s a spherical joint created with a position of 0.5 rad and a velocity of 0.7 rad/s about z (its link placed at 0.5 rad)
  setup: the link is placed at 0.5000 rad (expected 0.5)
  right after the creation the joint reads 0.0000 rad and 0.0000 rad/s (expected 0.5 and 0.7)
  after one step: 0.5000 rad (expected above 0.505: the 0.7 rad/s moved it), link turned 0.5000 rad, PxGetJointData() 0.5000 rad (expected both the same)
  => FAIL

S2  a revolute joint about z at rest at 0 rad, given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData()
  right after the call the joint reads 0.0000 rad and 0.0000 rad/s (expected 0.3 and -0.4)
  after one step: 0.0000 rad (expected between 0.28 and 0.295), link turned 0.0000 rad, PxGetJointData() 0.3000 rad (expected both the same)
  => FAIL

S3  a revolute joint moved from twist to swing2, with a swing2 position of 0.3 rad in the same PxSetJointData() call
  after one step swing2 reads 0.0000 rad and the link is turned 0.0000 rad about z (expected 0.3 and 0.3)
  => FAIL

S4  a spherical joint turning at 2 rad/s about swing1; swing1 locked for one step, then unlocked again
  setup: swing1 turns at 1.9970 rad/s before it is locked (expected about 2)
  one step after it is unlocked again swing1 turns at 0.0000 rad/s (expected 0: nothing turned it while it was locked)
  => PASS

T   a joint frame turned 90 degrees about y through PxSetJointData(), then a position written through PxApplyArticulationCache()
  setup: the link is turned 0.000000 rad about y before the frame change (expected 0)
  right after the second cache write the link is turned 0.0000 rad about y (expected -1.5708: placed with the new child frame)
  => FAIL

U   caches created before a joint change that altered the dof layout, used after the change took effect (one step)
  3 -> 1 dofs, a cache made for 3 dofs: the copy raised 0 error(s) and left 7 / 7 / 7 as 0.0000 / 7.0000 / 7.0000; the apply raised 0 error(s) and turned the link 0.000000 rad (expected 1 error each, the cache unchanged, the link not turned)
  1 -> 3 dofs, a cache made for 1 dof: the copy raised 0 error(s); jointPosition[0], jointForce[0] and jointTargetPositions[0] went from 7 to -0.0000 / -0.0000 / -0.0000 (expected 1 error and 7 / 7 / 7)
  a cache created after the changes: the copy raised 0 error(s) (expected 0)
  => FAIL

U2  a cache created before a joint change that alters the dof layout (3 -> 1 dofs), used right after the PxSetJointData() call
  the copy raised 0 error(s) and left 7 / 7 / 7 as -0.0000 / -0.0000 / -0.0000 (expected 1 error and the cache unchanged: the call applies the change first, which makes the cache stale)
  => FAIL

1/8 cases passed
```

</details>

<details>
<summary>Output with the fix</summary>

```
S1  a revolute joint created with a position of 0.5 rad and a velocity of 0.7 rad/s about z (its link placed at 0.5 rad)
  setup: the link is placed at 0.5000 rad (expected 0.5)
  right after the creation the joint reads 0.5000 rad and 0.7000 rad/s (expected 0.5 and 0.7)
  after one step: 0.5117 rad (expected above 0.505: the 0.7 rad/s moved it), link turned 0.5117 rad, PxGetJointData() 0.5117 rad (expected both the same)
  => PASS

S1s a spherical joint created with a position of 0.5 rad and a velocity of 0.7 rad/s about z (its link placed at 0.5 rad)
  setup: the link is placed at 0.5000 rad (expected 0.5)
  right after the creation the joint reads 0.5000 rad and 0.7000 rad/s (expected 0.5 and 0.7)
  after one step: 0.5117 rad (expected above 0.505: the 0.7 rad/s moved it), link turned 0.5117 rad, PxGetJointData() 0.5117 rad (expected both the same)
  => PASS

S2  a revolute joint about z at rest at 0 rad, given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData()
  right after the call the joint reads 0.3000 rad and -0.4000 rad/s (expected 0.3 and -0.4)
  after one step: 0.2933 rad (expected between 0.28 and 0.295), link turned 0.2933 rad, PxGetJointData() 0.2933 rad (expected both the same)
  => PASS

S3  a revolute joint moved from twist to swing2, with a swing2 position of 0.3 rad in the same PxSetJointData() call
  after one step swing2 reads 0.3000 rad and the link is turned 0.3000 rad about z (expected 0.3 and 0.3)
  => PASS

S4  a spherical joint turning at 2 rad/s about swing1; swing1 locked for one step, then unlocked again
  setup: swing1 turns at 1.9970 rad/s before it is locked (expected about 2)
  one step after it is unlocked again swing1 turns at 0.0000 rad/s (expected 0: nothing turned it while it was locked)
  => PASS

T   a joint frame turned 90 degrees about y through PxSetJointData(), then a position written through PxApplyArticulationCache()
  setup: the link is turned 0.000000 rad about y before the frame change (expected 0)
  right after the second cache write the link is turned -1.5708 rad about y (expected -1.5708: placed with the new child frame)
  => PASS

U   caches created before a joint change that altered the dof layout, used after the change took effect (one step)
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  PhysX error 4: PxApplyArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  3 -> 1 dofs, a cache made for 3 dofs: the copy raised 1 error(s) and left 7 / 7 / 7 as 7.0000 / 7.0000 / 7.0000; the apply raised 1 error(s) and turned the link 0.000000 rad (expected 1 error each, the cache unchanged, the link not turned)
  1 -> 3 dofs, a cache made for 1 dof: the copy raised 1 error(s); jointPosition[0], jointForce[0] and jointTargetPositions[0] went from 7 to 7.0000 / 7.0000 / 7.0000 (expected 1 error and 7 / 7 / 7)
  a cache created after the changes: the copy raised 0 error(s) (expected 0)
  => PASS

U2  a cache created before a joint change that alters the dof layout (3 -> 1 dofs), used right after the PxSetJointData() call
  PhysX error 4: PxCopyInternalStateToArticulationCache: the cache was created before a joint change altered the dof layout of the articulation; create a new cache. Call will be ignored.
  the copy raised 1 error(s) and left 7 / 7 / 7 as 7.0000 / 7.0000 / 7.0000 (expected 1 error and the cache unchanged: the call applies the change first, which makes the cache stale)
  => PASS

8/8 cases passed
```

</details>

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name; without arguments all cases run.

<details>
<summary>Source</summary>

```cpp
// Immediate mode: joint positions, joint velocities and caches.
// PxArticulationJointDataRC::jointPos / jointVel are only copied into the joint cores: neither PxEndCreateArticulationRC() nor PxSetJointData()
// puts them into the per-dof arrays the simulation uses, and PxGetJointData() reports the joint cores' values. The cache calls do not apply
// the joint changes PxSetJointData() recorded, and a cache created before a change of the dof layout is used after it without an error.
// Cases (fixed base, no gravity, one link 1 m long along x; arguments: the names of the cases to run; default: all; exit code: the number of
// failed cases):
//   S1   a revolute joint about z created with a position of 0.5 rad and a velocity of 0.7 rad/s (its link placed at 0.5 rad)
//   S1s  the same with a spherical joint (three dofs), the values on swing2
//   S2   a revolute joint about z at rest, given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData()
//   S3   a revolute joint moved from x (twist) to z (swing2) with a swing2 position of 0.3 rad in the same PxSetJointData() call
//   S4   a spherical joint turning at 2 rad/s about swing1; swing1 locked for a step, then unlocked again
//   T    a joint frame turned 90 degrees about y through PxSetJointData(), then a position written through PxApplyArticulationCache()
//   U    caches created before a joint change that altered the dof layout (3 -> 1 dofs, then 1 -> 3), used after it took effect
//   U2   a cache created before such a change (3 -> 1 dofs), used right after the PxSetJointData() call, before any step
// Every case first checks its own setup where it has one: a case whose setup did not take prints SETUP-INVALID instead of PASS or FAIL.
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
    printf("%s a %s joint created with a position of 0.5 rad and a velocity of 0.7 rad/s about z (its link placed at 0.5 rad)\n", spherical ? "S1s" : "S1 ",
        spherical ? "spherical" : "revolute");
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

    printf("  setup: the link is placed at %.4f rad (expected 0.5)\n", placed);
    printf("  right after the creation the joint reads %.4f rad and %.4f rad/s (expected 0.5 and 0.7)\n", position, velocity);
    printf("  after one step: %.4f rad (expected above 0.505: the 0.7 rad/s moved it), link turned %.4f rad, PxGetJointData() %.4f rad (expected both the same)\n",
        stepped, turned, reported);
    const bool setup = got && PxAbs(placed - 0.5f) < 1e-5f;
    return verdict(setup && PxAbs(position - 0.5f) < 1e-6f && PxAbs(velocity - 0.7f) < 1e-6f && stepped > 0.505f && PxAbs(turned - stepped) < 1e-4f &&
        PxAbs(reported - stepped) < 1e-6f, setup);
}

static bool caseSetPositionLater()   // S2
{
    printf("S2  a revolute joint about z at rest at 0 rad, given a position of 0.3 rad and a velocity of -0.4 rad/s through PxSetJointData()\n");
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

    printf("  right after the call the joint reads %.4f rad and %.4f rad/s (expected 0.3 and -0.4)\n", position, velocity);
    printf("  after one step: %.4f rad (expected between 0.28 and 0.295), link turned %.4f rad, PxGetJointData() %.4f rad (expected both the same)\n",
        stepped, turned, reported);
    return verdict(PxAbs(position - 0.3f) < 1e-6f && PxAbs(velocity + 0.4f) < 1e-6f && stepped < 0.295f && stepped > 0.28f && PxAbs(turned - stepped) < 1e-4f &&
        PxAbs(reported - stepped) < 1e-6f, true);
}

static bool caseNewAxisTakesGivenPosition()   // S3
{
    printf("S3  a revolute joint moved from twist to swing2, with a swing2 position of 0.3 rad in the same PxSetJointData() call\n");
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

    printf("  after one step swing2 reads %.4f rad and the link is turned %.4f rad about z (expected 0.3 and 0.3)\n", position, turned);
    return verdict(PxAbs(position - 0.3f) < 1e-5f && PxAbs(turned - 0.3f) < 1e-4f, true);
}

static bool caseRelockedAxis()   // S4
{
    printf("S4  a spherical joint turning at 2 rad/s about swing1; swing1 locked for one step, then unlocked again\n");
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

    printf("  setup: swing1 turns at %.4f rad/s before it is locked (expected about 2)\n", before);
    printf("  one step after it is unlocked again swing1 turns at %.4f rad/s (expected 0: nothing turned it while it was locked)\n", after);
    const bool setup = locked && unlocked && PxAbs(before - 2.0f) < 0.1f;
    return verdict(setup && PxAbs(after) < 1e-5f, setup);
}

static bool caseCacheWriteUsesNewJointFrame()   // T
{
    printf("T   a joint frame turned 90 degrees about y through PxSetJointData(), then a position written through PxApplyArticulationCache()\n");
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

    printf("  setup: the link is turned %.6f rad about y before the frame change (expected 0)\n", before);
    printf("  right after the second cache write the link is turned %.4f rad about y (expected -1.5708: placed with the new child frame)\n", turned);
    const bool setup = PxAbs(before) < 1e-5f;
    return verdict(setup && PxAbs(turned + PxHalfPi) < 1e-4f, setup);
}

static bool caseStaleCaches()   // U
{
    printf("U   caches created before a joint change that altered the dof layout, used after the change took effect (one step)\n");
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

    printf("  3 -> 1 dofs, a cache made for 3 dofs: the copy raised %u error(s) and left 7 / 7 / 7 as %.4f / %.4f / %.4f; the apply raised %u error(s) and turned the link %.6f rad"
        " (expected 1 error each, the cache unchanged, the link not turned)\n", copyErrors, copied[0], copied[1], copied[2], applyErrors, turned);
    printf("  1 -> 3 dofs, a cache made for 1 dof: the copy raised %u error(s); jointPosition[0], jointForce[0] and jointTargetPositions[0] went from 7 to %.4f / %.4f / %.4f"
        " (expected 1 error and 7 / 7 / 7)\n", growErrors, smallAfter[0], smallAfter[1], smallAfter[2]);
    printf("  a cache created after the changes: the copy raised %u error(s) (expected 0)\n", freshErrors);
    return verdict(changed && copyErrors == 1 && copied[0] == 7.0f && copied[1] == 7.0f && copied[2] == 7.0f && applyErrors == 1 && turned < 1e-6f &&
        growErrors == 1 && smallAfter[0] == 7.0f && smallAfter[1] == 7.0f && smallAfter[2] == 7.0f && freshErrors == 0, changed);
}

static bool caseStaleCacheBeforeStep()   // U2
{
    printf("U2  a cache created before a joint change that alters the dof layout (3 -> 1 dofs), used right after the PxSetJointData() call\n");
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
    printf("  the copy raised %u error(s) and left 7 / 7 / 7 as %.4f / %.4f / %.4f (expected 1 error and the cache unchanged: the call applies the change"
        " first, which makes the cache stale)\n", copyErrors, cache->jointPosition[0], cache->jointPosition[1], cache->jointPosition[2]);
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

- The program of the report about the dof layout changes passes all its cases with both fixes, and prints exactly the same as with that fix alone.
