# Machine Vision & Perception

This workstream teaches the robot to see the plants.

`tuwrc_stem_targets` loads recorded PLY clouds, finds geometric stem and leaf
attachment hypotheses, orders N1/N2 on a supported principal stem, and proposes
5-mm-above-N2 contacts with a 15-mm tip offset. Its core runs without ROS through
`tools/stem-targets`; live capture/detection adapters use the same policy.
See `docs/live_harvest_usage.md` for parameters, output, and limitations.

Add ROS packages for camera processing, point-cloud processing, plant
readiness detection, stem detection, and cut-coordinate estimation here.

Outputs consumed by other workstreams should use contracts from
`src/shared/tuwrc_interfaces/`.
