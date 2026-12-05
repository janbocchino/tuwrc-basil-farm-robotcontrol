# Robot Control & Motion Planning

This workstream owns the existing robot platform and moves the rail and arm
through free space to a safe pre-cut pose.

Its ROS packages cover hardware drivers, MoveIt configuration, mock hardware,
operator controls, and motion examples.

`tuwrc_stem_grasp_planner` provides MoveIt planning/execution helpers for the
stem-grasp action, using farm collision primitives extracted from the current
expanded URDF, occupied cloud voxels, and narrow jaw/target contact rules.

The workstream consumes targets from perception and hands control to
manipulation before the final contact and cutting behavior.
