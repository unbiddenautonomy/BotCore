# SO-101 meshes

From [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), `Simulation/SO101/assets`, under the Apache License 2.0 (copy in `LICENSE`). Copyright TheRobotStudio and contributors.

Changes made here, as the licence asks us to state:

- `visual/`: the upstream meshes, decimated to at most a few thousand faces each with quadric decimation, to keep the repository small.
- `collision/`: one convex hull per upstream mesh, simplified, then grown until it encloses every vertex of the original part (the two servo bodies use an oriented bounding box instead). They bound the real parts, which is what planning and the footprint checks need.

The URDF macro that uses them, `urdf/so101.urdf.xacro`, is generated from the upstream `so101_new_calib.urdf` by `scripts/import_so101.py`.
