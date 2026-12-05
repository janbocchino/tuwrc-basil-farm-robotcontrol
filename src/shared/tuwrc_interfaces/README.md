# Shared ROS Interfaces

This ROS interface package supplies `StemGraspTarget` and the `GraspStem`
action used by perception, planning, and manipulation.

- All positions, diameters, and occupied-voxel sizes are metres. Jaw opening
  is travel **per jaw** (joint 6, 0–0.017 m).
- The header identifies the cloud frame and original capture time.
  Replaying an old file does not create a fresh physical observation.
- Grasp/pregrasp pose arrays have equal lengths and describe alternative
  orientations at one stem centre. TCP +Z approaches, +Y follows the stem,
  and X is the jaw-closing axis, following the current tool URDF.
- `obstacle_centers` are occupied voxel centres in the same frame. Only the
  intended contact interval is replaced by a stem cylinder in the scene.
- `plan` never sends motion goals. `mock` requires the mock hardware node.
  `hardware` requires server opt-in, a live registered target, fresh capture
  time, and ready drivers. The recorded-file client exposes plan/mock only.
- A successful closure returns `closure_commanded`. Physical grasp
  verification remains an external observation, not an inferred result.

Changes here can affect perception, robot control, and manipulation at the
same time and therefore need cross-team review.
