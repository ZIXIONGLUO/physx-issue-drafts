# Articulations: mimic joints and fixed tendon joints accept an axis without a degree of freedom, and the solver then uses an invalid dof index

## Summary

A mimic joint couples one axis of each of two joints. A fixed tendon joint below the tendon root acts on one axis of its link's inbound joint. In both cases the CPU solver turns the axis into a dof index through the joint's `invDofIds` table and uses that index without a check.

A locked axis has no dof, and `configureJointDofs()` writes the `invDofIds` entries of free axes only:

- If the axis was never free, its entry is still `0xff` from the joint core's constructor. The solver then indexes 255 elements past the joint's dofs: it writes into a local `PxReal[3]` and reads a local `PxReal[3][3]` on the stack, and it reads the articulation's dof arrays on the heap.
- If the axis was free before and was locked later, its entry keeps its old dof index (the stale entry of #506), which can now belong to another joint.

Nothing prevents this. `createMimicJoint()` and `createTendonJoint()` do not look at the axis's motion, and `setMotion()` locks an axis that a mimic joint or a tendon joint uses. No error is reported. The tendon setup has a `PX_ASSERT` on the axis's motion, which only debug builds compile in (`PX_ENABLE_ASSERTS` follows `PX_DEBUG`, `PxPreprocessor.h:247-251`); the mimic joint setup has none.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the reproduction program below, drawn from the link poses recorded at every step. Fixed base, no gravity, no damping, no joint friction; both revolute joints start at 1 rad/s.

- Row 1: `createMimicJoint()` on the locked eSWING1 axis of joint 1. Left (PhysX 5.9.0): the mimic joint is created without an error. There is nothing it could couple, yet joint 2 stays at 0 the whole time. The grey chain behind it is the same articulation without the mimic joint. Right (with the fix): `createMimicJoint()` returns NULL with an error, and the chain moves exactly like the grey one.
- Row 2: a valid mimic joint (twist of joint 1 with twist of joint 2), then `setMotion()` locks the twist of joint 1 while the articulation is out of the scene. Left: joint 2 starts at 1 rad/s and nothing acts on it, yet it never moves. The locked axis kept its old dof index 0, which is now joint 2's own dof, so the mimic joint couples joint 2 with itself. Right: `setMotion()` is refused with an error, and the mimic joint keeps working (mirror motion).

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

`configureJointDofs()` writes `invDofIds` for free axes only (`physx/source/lowleveldynamics/include/DyFeatherstoneArticulationJointData.h:70-90`). A locked axis keeps `0xff` from the constructor (`DyArticulationJointCore.h:135`) or its previous index:

```cpp
for (PxU8 i = 0; i < DY_MAX_DOF; ++i)
{
    if (joint->motion[i] != PxArticulationMotion::eLOCKED)
    {
        joint->invDofIds[i] = nbDof;
        joint->dofIds[nbDof] = i;
        ...
```

The mimic joint uses the entry as an index (`physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp`):

```cpp
// setupMimicJointInternal(), lines 213-214
const PxU32 dofA = artData.getLink(linkA).inboundJoint->invDofIds[mimicJointCore.axisA];
const PxU32 dofB = artData.getLink(linkB).inboundJoint->invDofIds[mimicJointCore.axisB];

// computeMimicJointSelfResponse(), lines 58-59
const PxReal testJointImpulses[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
const PxReal* testJointImpulse = testJointImpulses[dof];

// solveInternalMimicJointConstraints(), lines 290, 297-301, 306-319
const PxReal qA = jointPositions[jointOffsetA + dofA];
PxReal jointDofSpeedsA[3] = {0, 0, 0};
qADot = jointDofSpeedsA[dofA];
PxReal jointImpulseA[3] = {0, 0, 0};
jointImpulseA[dofA] = jointDofImpA;
```

So does the fixed tendon setup (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2762-2767`, and the same lookup at 2958-2961):

```cpp
PX_ASSERT(joint.motion[tendonJointAxis] != PxArticulationMotion::eLOCKED);

//Cm::SpatialVector cImpulse;
PxU32 dofIndex = joint.invDofIds[tendonJointAxis];

tendonJoint.startJointOffset = PxTo16(jointDatum.jointOffset + dofIndex);
```

`createMimicJoint()` (`NpArticulationReducedCoordinate.cpp`) and `createTendonJoint()` (`NpArticulationTendon.cpp`) do not check the axis's motion, and `setMotion()` (`NpArticulationJointReducedCoordinate.cpp`) does not check whether a mimic joint or a tendon joint uses the axis.

## Fix

A suggestion (4 files, +105 lines):

- `createMimicJoint()` refuses an axis without a degree of freedom (locked, or any axis of a fixed joint).
- `createTendonJoint()` does the same below the tendon root. The root's axis is not used, so it is not checked.
- `setMotion()` refuses to lock an axis that a mimic joint or a tendon joint uses, and `setJointType()` refuses a type that would leave such an axis without a degree of freedom.
- The mimic joint solver skips an entry without a dof instead of indexing with it. This is only a safety net: the checks above refuse every way we know to get there.

```diff
diff --git a/physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp b/physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp
index 83c44d370..86968b9bc 100644
--- a/physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp
+++ b/physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp
@@ -213,6 +213,23 @@ static void setupMimicJointInternal
 	const PxU32 dofA = artData.getLink(linkA).inboundJoint->invDofIds[mimicJointCore.axisA];
 	const PxU32 dofB = artData.getLink(linkB).inboundJoint->invDofIds[mimicJointCore.axisB];
 
+	//An axis without a dof has the index 0xff. The API refuses such a mimic joint; if one gets here anyway, it does nothing
+	//(a zero reciprocal effective inertia is skipped by the solver) instead of indexing past the dof arrays.
+	PX_ASSERT(dofA != 0xff && dofB != 0xff);
+	if(dofA == 0xff || dofB == 0xff)
+	{
+		mimicJointInternal.gearRatio = mimicJointCore.gearRatio;
+		mimicJointInternal.offset = mimicJointCore.offset;
+		mimicJointInternal.naturalFrequency = mimicJointCore.naturalFrequency;
+		mimicJointInternal.dampingRatio = mimicJointCore.dampingRatio;
+		mimicJointInternal.linkA = linkA;
+		mimicJointInternal.linkB = linkB;
+		mimicJointInternal.dofA = 0;
+		mimicJointInternal.dofB = 0;
+		mimicJointInternal.recipEffectiveInertia = 0.0f;
+		return;
+	}
+
 	//Compute all 4 response terms.
 	const PxReal rAA = computeMimicJointSelfResponse(linkA, dofA, artData);
 	const PxReal rBB = computeMimicJointSelfResponse(linkB, dofB, artData);
@@ -275,6 +292,8 @@ void FeatherstoneArticulation::solveInternalMimicJointConstraints(const PxReal d
 
 		//Get the responses of the mimic joint.
 		const PxReal mimicJointRecipEffectiveInertia = internalMimicJoint.recipEffectiveInertia;
+		if(mimicJointRecipEffectiveInertia == 0.0f)
+			continue;	//set up without a dof (see setupMimicJointInternal)
 
 		//Get the dofs involved in the mimic joint.
 		//We need these to work out the joint dof speeds and positions.
diff --git a/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp b/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
index ef60ba0ef..71b6e5601 100644
--- a/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
+++ b/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
@@ -29,11 +29,61 @@
 #include "NpCheck.h"
 #include "NpArticulationJointReducedCoordinate.h"
 #include "NpArticulationReducedCoordinate.h"
+#include "NpArticulationMimicJoint.h"
+#include "NpArticulationTendon.h"
 
 #include "omnipvd/NpOmniPvdSetData.h"
 
 using namespace physx;
 
+// True if a mimic joint, or a fixed tendon joint below the tendon root, of the articulation acts on this axis of this joint.
+// The solver looks up the dof of such an axis (invDofIds) and uses it as an index; an axis without a dof gives 0xff.
+static bool isAxisUsedByMimicJointOrTendon(NpArticulationJointReducedCoordinate& joint, PxArticulationAxis::Enum axis)
+{
+	NpArticulationReducedCoordinate& articulation = static_cast<NpArticulationReducedCoordinate&>(joint.getChild().getArticulation());
+	const PxArticulationJointReducedCoordinate* self = &joint;
+	PxArray<NpArticulationMimicJoint*>& mimicJoints = articulation.getMimicJoints();
+	for(PxU32 i = 0; i < mimicJoints.size(); i++)
+	{
+		if((&mimicJoints[i]->getJointA() == self && mimicJoints[i]->getAxisA() == axis) || (&mimicJoints[i]->getJointB() == self && mimicJoints[i]->getAxisB() == axis))
+			return true;
+	}
+	const PxArticulationLink* link = &joint.getChildArticulationLink();
+	PxArray<NpArticulationFixedTendon*>& tendons = articulation.getFixedTendons();
+	for(PxU32 t = 0; t < tendons.size(); t++)
+	{
+		const PxU32 nbJoints = tendons[t]->getNbTendonJoints();
+		for(PxU32 j = 0; j < nbJoints; j++)
+		{
+			PxArticulationTendonJoint* tendonJoint = NULL;
+			if(tendons[t]->getTendonJoints(&tendonJoint, 1, j) != 1 || !tendonJoint || !tendonJoint->getParent())
+				continue;	// the tendon root's axis is not used
+			PxArticulationAxis::Enum tendonAxis;
+			PxReal coefficient, recipCoefficient;
+			tendonJoint->getCoefficient(tendonAxis, coefficient, recipCoefficient);
+			if(tendonJoint->getLink() == link && tendonAxis == axis)
+				return true;
+		}
+	}
+	return false;
+}
+
+// Whether a joint of this type can have a dof on this axis (prismatic: the linear axes; revolute and spherical: the angular axes).
+static bool jointTypeHasDofOnAxis(PxArticulationJointType::Enum jointType, PxArticulationAxis::Enum axis)
+{
+	switch(jointType)
+	{
+	case PxArticulationJointType::ePRISMATIC:
+		return axis >= PxArticulationAxis::eX;
+	case PxArticulationJointType::eREVOLUTE:
+	case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
+	case PxArticulationJointType::eSPHERICAL:
+		return axis < PxArticulationAxis::eX;
+	default:
+		return false;
+	}
+}
+
 //PX_SERIALIZATION
 
 NpArticulationJointReducedCoordinate* NpArticulationJointReducedCoordinate::createObject(PxU8*& address, PxDeserializationContext& context)
@@ -84,6 +134,16 @@ void NpArticulationJointReducedCoordinate::setJointType(PxArticulationJointType:
 	}
 	PX_CHECK_AND_RETURN(jointType != PxArticulationJointType::eUNDEFINED, "PxArticulationJointReducedCoordinate::setJointType valid joint type(ePRISMATIC, eREVOLUTE, eREVOLUTE_UNWRAPPED, eSPHERICAL, eFIX) need to be set");
 
+	for(PxU32 axis = 0; axis < PxArticulationAxis::eCOUNT; axis++)
+	{
+		const PxArticulationAxis::Enum ax = PxArticulationAxis::Enum(axis);
+		if(!jointTypeHasDofOnAxis(jointType, ax) && isAxisUsedByMimicJointOrTendon(*this, ax))
+		{
+			PxGetFoundation().error(PxErrorCode::eINVALID_OPERATION, PX_FL, "PxArticulationJointReducedCoordinate::setJointType(): a mimic joint or a fixed tendon joint uses an axis that would have no degree of freedom with this joint type. Call will be ignored.");
+			return;
+		}
+	}
+
 	OMNI_PVD_SET(OMNI_PVD_CONTEXT_HANDLE, PxArticulationJointReducedCoordinate, type, static_cast<PxArticulationJointReducedCoordinate&>(*this), jointType)
 
 	scSetJointType(jointType);
@@ -165,6 +225,12 @@ void NpArticulationJointReducedCoordinate::setMotion(PxArticulationAxis::Enum ax
 	PX_CHECK_AND_RETURN(getJointType() != PxArticulationJointType::eUNDEFINED, "PxArticulationJointReducedCoordinate::setMotion valid joint type(ePRISMATIC, eREVOLUTE, eREVOUTE_UNWRAPPED, eSPHERICAL or eFIX) has to be set before setMotion");
 	PX_CHECK_AND_RETURN(isValidMotion(axis, motion), "PxArticulationJointReducedCoordinate::setMotion illegal configuration for the joint type that is set.");
 
+	if(motion == PxArticulationMotion::eLOCKED && mCore.getMotion(axis) != PxArticulationMotion::eLOCKED && isAxisUsedByMimicJointOrTendon(*this, axis))
+	{
+		PxGetFoundation().error(PxErrorCode::eINVALID_OPERATION, PX_FL, "PxArticulationJointReducedCoordinate::setMotion(): a mimic joint or a fixed tendon joint uses this axis, so it cannot be locked. Call will be ignored.");
+		return;
+	}
+
 	scSetMotion(axis, motion);
 
 #if PX_SUPPORT_OMNI_PVD
diff --git a/physx/source/physx/src/NpArticulationReducedCoordinate.cpp b/physx/source/physx/src/NpArticulationReducedCoordinate.cpp
index f0313b3cc..f5c166cbd 100644
--- a/physx/source/physx/src/NpArticulationReducedCoordinate.cpp
+++ b/physx/source/physx/src/NpArticulationReducedCoordinate.cpp
@@ -641,6 +641,14 @@ PxArticulationMimicJoint* NpArticulationReducedCoordinate::createMimicJoint
 		return NULL;		
 	}
 
+	// A mimic joint couples two dofs. A locked axis, or any axis of a fixed joint, has none: the solver would look up the dof index 0xff.
+	if(jointA.getJointType() == PxArticulationJointType::eFIX || jointA.getMotion(axisA) == PxArticulationMotion::eLOCKED ||
+	   jointB.getJointType() == PxArticulationJointType::eFIX || jointB.getMotion(axisB) == PxArticulationMotion::eLOCKED)
+	{
+		PxGetFoundation().error(PxErrorCode::eINVALID_PARAMETER, PX_FL, "PxArticulationReducedCoordinate::createMimicJoint() requires axisA and axisB to have a degree of freedom (not locked, and not a fixed joint). Call will be ignored.");
+		return NULL;
+	}
+
 	NpArticulationMimicJoint* mimicJoint = NpFactory::getInstance().createNpArticulationMimicJoint(jointA, axisA, jointB, axisB, gearRatio, offset, naturalFrequency, dampingRatio);
 
 	mimicJoint->setHandle(mMimicJoints.size());
diff --git a/physx/source/physx/src/NpArticulationTendon.cpp b/physx/source/physx/src/NpArticulationTendon.cpp
index 02693f63b..461ec9ed7 100644
--- a/physx/source/physx/src/NpArticulationTendon.cpp
+++ b/physx/source/physx/src/NpArticulationTendon.cpp
@@ -743,6 +743,18 @@ PxArticulationTendonJoint* NpArticulationFixedTendon::createTendonJoint(PxArticu
 	PX_CHECK_AND_RETURN_NULL(link, "PxArticulationFixedTendon::createTendonJoint: Null pointer link provided. Need valid link.");
 	PX_CHECK_AND_RETURN_NULL(&link->getArticulation() == getArticulation(), "PxArticulationFixedTendon::createTendonJoint: Link from another articulation provided. Need valid link from same articulation.");
 
+	// Below the tendon root, a tendon joint acts on the dof of its axis in the link's inbound joint. A locked axis, or any axis of a fixed
+	// joint, has none: the solver would look up the dof index 0xff. The tendon root's axis is not used.
+	if(parent && link && link->getInboundJoint())
+	{
+		const PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
+		if(joint->getJointType() == PxArticulationJointType::eFIX || joint->getMotion(axis) == PxArticulationMotion::eLOCKED)
+		{
+			PxGetFoundation().error(PxErrorCode::eINVALID_PARAMETER, PX_FL, "PxArticulationFixedTendon::createTendonJoint(): the axis has no degree of freedom in the link's inbound joint (locked, or a fixed joint). Call will be ignored.");
+			return NULL;
+		}
+	}
+
 #if PX_CHECKED
 	if (parent)
 	{
```

## Reproduction

The program (full source below) builds a three-link articulation: fixed base, no gravity, no damping, no joint friction, two revolute joints about X (twist free, every other axis locked), both started at 1 rad/s. It runs four cases for 60 steps of 0.02 s and prints the joint positions and speeds every 10 steps:

- **control**: no mimic joint and no tendon.
- **mimic-locked**: `createMimicJoint(joint 1 eSWING1, joint 2 eTWIST)`. eSWING1 of joint 1 is locked and was never free, so its entry is `0xff`.
- **tendon-locked**: a fixed tendon rooted at link 1, with a tendon joint on link 2's eSWING1, which is locked and was never free.
- **mimic-locked-later**: a valid mimic joint (eTWIST of both joints). The articulation is removed from the scene, `setMotion(joint 1 eTWIST, eLOCKED)` is called, and it is added back.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| mimic-locked | created, no error; joint 2 stays near 0 (control: +0.18 rad at step 10, -0.22 rad at step 60) | `createMimicJoint()` returns NULL with an error; same motion as control |
| tendon-locked | created, no error; same motion as control in this scene (see Notes) | `createTendonJoint()` returns NULL with an error; same motion as control |
| mimic-locked-later | `setMotion()` applied, no error; joint 2, started at 1 rad/s, never moves | `setMotion()` refused with an error; the mimic joint keeps working |

The control case prints the same in both builds:

```
control
  setup: no mimic joint or tendon; 0 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.2058          0.1838            1.0761            0.7842
    20          0.4399          0.2850            1.2554            0.2522
    30          0.7120          0.2685            1.4430           -0.3543
    40          1.0175          0.1394            1.5860           -0.8505
    50          1.3412         -0.0537            1.6245           -0.9870
    60          1.6577         -0.2213            1.5316           -0.6580
  => all finite after 60 steps
```

Output with PhysX 5.9.0:

```
mimic-locked
  setup: createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned a mimic joint; 0 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.2627         -0.0002            1.3161           -0.0099
    20          0.5253         -0.0002            1.3155           -0.0081
    30          0.7878         -0.0001            1.3147           -0.0055
    40          1.0504         -0.0002            1.3154           -0.0077
    50          1.3130         -0.0002            1.3160           -0.0097
    60          1.5756         -0.0003            1.3163           -0.0105
  => all finite after 60 steps

tendon-locked
  setup: createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint; 0 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.2058          0.1838            1.0761            0.7842
    20          0.4399          0.2850            1.2554            0.2522
    30          0.7120          0.2685            1.4430           -0.3543
    40          1.0175          0.1394            1.5860           -0.8505
    50          1.3412         -0.0537            1.6245           -0.9870
    60          1.6577         -0.2213            1.5316           -0.6580
  => all finite after 60 steps

mimic-locked-later
  setup: setMotion(j1 eTWIST, eLOCKED) was applied; 0 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.0000          0.0000            0.0000            0.0000
    20          0.0000          0.0000            0.0000            0.0000
    30          0.0000          0.0000            0.0000            0.0000
    40          0.0000          0.0000            0.0000            0.0000
    50          0.0000          0.0000            0.0000            0.0000
    60          0.0000          0.0000            0.0000            0.0000
  => all finite after 60 steps
```

Output with the fix:

```
mimic-locked
  PhysX error 4: PxArticulationReducedCoordinate::createMimicJoint() requires axisA and axisB to have a degree of freedom (not locked, and not a fixed joint). Call will be ignored.
  setup: createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned NULL; 1 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.2058          0.1838            1.0761            0.7842
    20          0.4399          0.2850            1.2554            0.2522
    30          0.7120          0.2685            1.4430           -0.3543
    40          1.0175          0.1394            1.5860           -0.8505
    50          1.3412         -0.0537            1.6245           -0.9870
    60          1.6577         -0.2213            1.5316           -0.6580
  => all finite after 60 steps

tendon-locked
  PhysX error 4: PxArticulationFixedTendon::createTendonJoint(): the axis has no degree of freedom in the link's inbound joint (locked, or a fixed joint). Call will be ignored.
  setup: createTendonJoint(on l2, eSWING1 (locked)) returned NULL; 1 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.2058          0.1838            1.0761            0.7842
    20          0.4399          0.2850            1.2554            0.2522
    30          0.7120          0.2685            1.4430           -0.3543
    40          1.0175          0.1394            1.5860           -0.8505
    50          1.3412         -0.0537            1.6245           -0.9870
    60          1.6577         -0.2213            1.5316           -0.6580
  => all finite after 60 steps

mimic-locked-later
  PhysX error 8: PxArticulationJointReducedCoordinate::setMotion(): a mimic joint or a fixed tendon joint uses this axis, so it cannot be locked. Call will be ignored.
  setup: setMotion(j1 eTWIST, eLOCKED) was not applied; 1 PhysX error(s)
  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    10          0.3496         -0.3496            1.7481           -1.7481
    20          0.6993         -0.6993            1.7481           -1.7481
    30          1.0489         -1.0489            1.7481           -1.7481
    40          1.3985         -1.3985            1.7481           -1.7481
    50          1.7481         -1.7481            1.7481           -1.7481
    60          2.0978         -2.0978            1.7481           -1.7481
  => all finite after 60 steps
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
// A mimic joint or a fixed tendon joint that names an axis without a degree of freedom.
// A locked axis has no dof. Its entry in the joint's invDofIds table is still 0xff if the axis was never free, or its old dof index if it was
// free before (configureJointDofs only writes the free axes). The solver uses the entry as a dof index without a check.
// The public API gets there in three ways, all accepted by PhysX 5.9.0:
//   mimic-locked        createMimicJoint() on a locked axis
//   tendon-locked       createTendonJoint() on a locked axis
//   mimic-locked-later  a valid mimic joint; the articulation leaves the scene, setMotion() locks the coupled axis, it comes back
// The articulation: fixed base, no gravity, no damping, no joint friction, two revolute joints about X (twist free, every other axis locked), both started at
// 1 rad/s. "control" is the same articulation without a mimic joint or tendon. The program steps 60 times (0.02 s each) and prints the joint
// positions and speeds every 10 steps.
// "<program> --csv <case> <file>" writes the case's link positions at every step instead (for the animation).
#include "PxPhysicsAPI.h"
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct CountingErrorCallback : PxErrorCallback
{
    int count = 0;
    bool print = true;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        if (print)
            printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static CountingErrorCallback gErrors;

static PxArticulationLink* addLink(PxArticulationReducedCoordinate* art, PxArticulationLink* parent, const PxVec3& pos, PxMaterial& mat)
{
    PxArticulationLink* link = art->createLink(parent, PxTransform(pos));
    PxRigidActorExt::createExclusiveShape(*link, PxBoxGeometry(0.05f, 0.25f, 0.05f), mat);
    PxRigidBodyExt::setMassAndUpdateInertia(*link, 1.0f);
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    if (parent)
    {
        PxArticulationJointReducedCoordinate* j = link->getInboundJoint();
        j->setJointType(PxArticulationJointType::eREVOLUTE);   // about X
        j->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
        j->setFrictionParams(PxArticulationAxis::eTWIST, PxJointFrictionParams(0.0f, 0.0f, 0.0f));   // no joint friction
        j->setFrictionCoefficient(0.0f);                                                              // and the deprecated coefficient (default 0.05)
        j->setParentPose(PxTransform(PxVec3(0.0f, -0.25f, 0.0f)));
        j->setChildPose(PxTransform(PxVec3(0.0f, 0.25f, 0.0f)));
    }
    return link;
}

static void run(PxPhysics& physics, const char* name, FILE* csv)
{
    if (!csv)
        printf("%s\n", name);
    PxSceneDesc desc(physics.getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    PxScene* scene = physics.createScene(desc);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);

    PxArticulationReducedCoordinate* art = physics.createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    art->setSleepThreshold(0.0f);
    PxArticulationLink* root = addLink(art, NULL, PxVec3(0.0f, 3.0f, 0.0f), *mat);
    PxArticulationLink* l1 = addLink(art, root, PxVec3(0.0f, 2.5f, 0.0f), *mat);
    PxArticulationLink* l2 = addLink(art, l1, PxVec3(0.0f, 2.0f, 0.0f), *mat);
    PxArticulationJointReducedCoordinate* j1 = l1->getInboundJoint();
    PxArticulationJointReducedCoordinate* j2 = l2->getInboundJoint();

    const int errorsBefore = gErrors.count;
    const char* setup = "no mimic joint or tendon";
    if (!strcmp(name, "mimic-locked"))
        setup = art->createMimicJoint(*j1, PxArticulationAxis::eSWING1, *j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f)   // j1's eSWING1 is locked
            ? "createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned a mimic joint" : "createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned NULL";
    else if (!strcmp(name, "tendon-locked"))
    {
        PxArticulationFixedTendon* tendon = art->createFixedTendon();
        tendon->setStiffness(10.0f);
        PxArticulationTendonJoint* t0 = tendon->createTendonJoint(NULL, PxArticulationAxis::eTWIST, 1.0f, 1.0f, l1);       // tendon root
        setup = tendon->createTendonJoint(t0, PxArticulationAxis::eSWING1, 1.0f, 1.0f, l2)                                    // j2's eSWING1 is locked
            ? "createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint" : "createTendonJoint(on l2, eSWING1 (locked)) returned NULL";
    }
    else if (!strcmp(name, "mimic-locked-later"))
        art->createMimicJoint(*j1, PxArticulationAxis::eTWIST, *j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);                  // valid
    scene->addArticulation(*art);
    if (!strcmp(name, "mimic-locked-later"))
    {
        scene->removeArticulation(*art);
        j1->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eLOCKED);   // the axis the mimic joint couples
        setup = j1->getMotion(PxArticulationAxis::eTWIST) == PxArticulationMotion::eLOCKED
            ? "setMotion(j1 eTWIST, eLOCKED) was applied" : "setMotion(j1 eTWIST, eLOCKED) was not applied";
        scene->addArticulation(*art);
    }
    if (!csv)
        printf("  setup: %s; %d PhysX error(s)\n", setup, gErrors.count - errorsBefore);

    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    for (PxU32 i = 0; i < art->getDofs(); ++i)
        cache->jointVelocity[i] = 1.0f;
    art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);

    if (!csv)
        printf("  step   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)\n");
    bool allFinite = true;
    for (int step = 1; step <= 60; ++step)
    {
        scene->simulate(0.02f);
        scene->fetchResults(true);
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
        const PxU32 dofs = art->getDofs();
        for (PxU32 i = 0; i < dofs; ++i)
            allFinite = allFinite && std::isfinite(cache->jointPosition[i]) && std::isfinite(cache->jointVelocity[i]);
        const PxReal q1 = dofs > 1 ? cache->jointPosition[0] : 0.0f, q2 = cache->jointPosition[dofs - 1];
        const PxReal v1 = dofs > 1 ? cache->jointVelocity[0] : 0.0f, v2 = cache->jointVelocity[dofs - 1];
        if (csv)
        {
            const PxVec3 p1 = l1->getGlobalPose().p, p2 = l2->getGlobalPose().p;
            const PxVec3 a1 = l1->getGlobalPose().q.rotate(PxVec3(0.0f, 0.25f, 0.0f)), a2 = l2->getGlobalPose().q.rotate(PxVec3(0.0f, 0.25f, 0.0f));
            fprintf(csv, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", step, p1.y, p1.z, a1.y, a1.z, p2.y, p2.z, a2.y, a2.z, v1, v2);
        }
        else if (step % 10 == 0)
            printf("  %4d   %13.4f   %13.4f   %15.4f   %15.4f\n", step, q1, q2, v1, v2);
    }
    if (!csv)
        printf("  => %s after 60 steps\n\n", allFinite ? "all finite" : "NOT finite");
    cache->release();
    scene->release();
    dispatcher->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        gErrors.print = false;
        fprintf(f, "step,l1y,l1z,l1hy,l1hz,l2y,l2z,l2hy,l2hz,v1,v2\n");
        run(*physics, argv[2], f);
        fclose(f);
    }
    else
    {
        run(*physics, "control", NULL);
        run(*physics, "mimic-locked", NULL);
        run(*physics, "tendon-locked", NULL);
        run(*physics, "mimic-locked-later", NULL);
    }
    physics->release();
    foundation->release();
    return 0;
}
```

## Notes

- In the tendon case the solver reads `getJointPositions()[startJointOffset]` with `startJointOffset = jointOffset + 255` while it solves the tendon (`DyFeatherstoneArticulation.cpp:4810`). In this small scene the value it reads happens not to change the motion. What it reads depends on the memory after the articulation's dof arrays, not on the scene.
- We confirmed both mimic cases with a temporary `printf` after `DyArticulationMimicJoint.cpp:214` (not part of the fix). mimic-locked: `dofA` is 255 while joint 1 has 1 dof. mimic-locked-later: `dofA` is 0 while joint 1 has 0 dofs, and `dofB` is 0; both joints start at dof offset 0, so both indices point to joint 2's dof.
- Row 2 of the animation goes through the stale entry of #506. With that entry reset to `0xff`, the same case would index out of range like row 1.
- The GPU articulation code looks the dof up the same way (`physx/source/gpuarticulation/src/CUDA/internalConstraints2.cu:641`). We build and test the CPU library only.
