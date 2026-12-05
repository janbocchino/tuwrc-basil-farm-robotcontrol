# Shared ROS Interfaces

This ROS interface package supplies `StemGraspTarget`, `GraspStem`,
`HarvestPlant`, `CapturePlant`, `DetectStemTarget`, and `VerifyGrasp`.

- All positions, diameters, and occupied-voxel sizes are metres. Jaw opening
  is travel **per jaw** (joint 6, 0–0.017 m).
- The header identifies the cloud frame and original capture time.
  Replaying an old file does not create a fresh physical observation.
- Tip/pregrasp/contact arrays have equal lengths. Contacts share one stem
  centre; the tip is 15 mm ahead of each contact along its own +Z. N1, N2,
  and the cut 5 mm above N2 are explicit. TCP +Z approaches, +Y follows the stem,
  and X is the jaw-closing axis, following the current tool URDF.
- `obstacle_centers` are occupied voxel centres in the same frame. Only the
  intended contact interval is replaced by a stem cylinder in the scene.
- `plan` never sends motion goals. `mock` requires the mock hardware node.
  `hardware` requires server opt-in, a live registered target, fresh capture
  time, and ready drivers. The recorded-file client exposes plan/mock only.
- A successful closure returns `closure_commanded`. Physical grasp
  verification remains an external observation, not an inferred result.

`HarvestPlant` plans observation travel in default `plan` mode and runs the
fresh capture/detect/grasp sequence in explicit mock/hardware modes. Station
and scan IDs must match across every response; capture stamps must postdate
the observation settle event. Hardware requires measured depth/registration
error bounds and fresh non-simulated grasp-verification evidence. A task may
only retreat after its requested independent verification passes.

Changes here can affect perception, robot control, and manipulation at the
same time and therefore need cross-team review.
