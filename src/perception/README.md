# Machine Vision & Perception

This workstream teaches the robot to see the plants.

`tuwrc_stem_targets` loads recorded PLY clouds, finds geometric stem and leaf
attachment hypotheses, and proposes below-node grasp poses with observed
jaw-clearance checks. Its core runs without ROS through `tools/stem-targets`.
See `docs/stem_grasp_usage.md` for parameters, output, and limitations.

Add ROS packages for camera processing, point-cloud processing, plant
readiness detection, stem detection, and cut-coordinate estimation here.

Outputs consumed by other workstreams should use contracts from
`src/shared/tuwrc_interfaces/`.
