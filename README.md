# PhysX issue drafts

Draft reports for NVIDIA-Omniverse/PhysX, not filed yet.

Each folder holds the report (`README.md`), its animation and the reproduction program (`repro.cpp`).

Most also hold a suggested fix as a diff (`fix.diff`). The diffs apply to PhysX 5.9.0 (`517a0073`), one of them on top of another fix.

Every program was run on PhysX 5.9.0, with the fix where there is one, and on the current `main` (`da950a3`). `main` shows the same problems.

Each program builds with the five static libraries its report names.

| Folder | Problem | Suggested fix |
|---|---|---|
| [mimic-joint-and-tendon-on-axis-without-dof](mimic-joint-and-tendon-on-axis-without-dof/) | Mimic joint or tendon on a locked axis: out-of-bounds access | 8 files, +76 / -16 lines |
| [joint-velocity-limit-read-by-dof-index](joint-velocity-limit-read-by-dof-index/) | Max joint velocity is taken from the wrong axis | 2 files, +3 / -3 lines |
| [immediate-mode-set-joint-data-dof-layout-change](immediate-mode-set-joint-data-dof-layout-change/) | Immediate mode: changing a joint's axes loses joint state | 2 files, +185 / -37 lines |
| [immediate-mode-joint-data-positions-and-caches](immediate-mode-joint-data-positions-and-caches/) | Immediate mode ignores joint positions and velocities | 1 file, +88 / -32 lines, on top of the previous fix |
| [set-root-global-pose-spherical-joints-and-joint-frames](set-root-global-pose-spherical-joints-and-joint-frames/) | setRootGlobalPose() misplaces links behind spherical joints | 1 file, +6 / -117 lines |
| [joint-forces-lost-when-readded-to-scene](joint-forces-lost-when-readded-to-scene/) | Joint forces are lost when an articulation is re-added | 2 files, +15 / -2 lines |
| [set-joint-type-spherical-drive-target-range](set-joint-type-spherical-drive-target-range/) | Drive target beyond Pi makes a spherical joint spin forever | 4 files, +63 / -2 lines |
| [spherical-joint-locked-axis-turn-dropped](spherical-joint-locked-axis-turn-dropped/) | Spherical joint with a locked axis jumps when re-added | none: a design question, three options in the report |
