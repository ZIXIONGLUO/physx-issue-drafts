# PhysX issue drafts

Draft reports for NVIDIA-Omniverse/PhysX, not filed. Each folder holds the report (`README.md`), its animation, the reproduction program (`repro.cpp`) and, where there is one, the suggested fix as a diff against PhysX 5.9.0 (`517a0073`, `fix.diff`). Every reproduction was run on PhysX 5.9.0, on 5.9.0 with the fix, and on the current `main` (`da950a3`), which shows the same problems. Each program builds with the five static libraries its report names.

| Folder | Problem | Suggested fix |
|---|---|---|
| [mimic-joint-and-tendon-on-axis-without-dof](mimic-joint-and-tendon-on-axis-without-dof/) | Mimic joints and fixed tendon joints accept a locked axis, and the solver then uses an invalid dof index | 8 files, +76 / -16 lines |
| [joint-velocity-limit-read-by-dof-index](joint-velocity-limit-read-by-dof-index/) | The maximum joint velocity is stored per axis, but the CPU step and the inverse dynamics queries read it by dof index | 2 files, +3 / -3 lines |
| [immediate-mode-set-joint-data-dof-layout-change](immediate-mode-set-joint-data-dof-layout-change/) | Immediate mode: after `PxSetJointData()` changes the unlocked axes of a joint, drive targets and joint state are lost and the motion matrices are not recomputed | 2 files, +185 / -37 lines |
| [immediate-mode-joint-data-positions-and-caches](immediate-mode-joint-data-positions-and-caches/) | Immediate mode: joint positions and velocities given in the joint data never reach the simulation, and the cache calls ignore pending joint changes | 1 file, +88 / -32 lines, on top of the previous fix |
| [set-root-global-pose-spherical-joints-and-joint-frames](set-root-global-pose-spherical-joints-and-joint-frames/) | `setRootGlobalPose()` places the links behind spherical joints differently from `updateKinematic()`, and uses old joint frames after a joint frame change | 1 file, +6 / -117 lines |
| [joint-forces-lost-when-readded-to-scene](joint-forces-lost-when-readded-to-scene/) | Joint forces and drive targets written through a cache are lost when an articulation is removed from the scene and added back | 2 files, +15 / -2 lines |
| [set-joint-type-spherical-drive-target-range](set-joint-type-spherical-drive-target-range/) | The drive of a spherical joint with one unlocked axis turns the link round and round when its target is outside [-Pi, Pi], and `setJointType(eSPHERICAL)` keeps such targets from a revolute joint | 4 files, +63 / -2 lines |
| [spherical-joint-locked-axis-turn-dropped](spherical-joint-locked-axis-turn-dropped/) | A spherical joint with one locked axis reaches orientations its joint positions cannot describe, and placing the links from the joint positions drops the difference | none: a design question, three options in the report |
