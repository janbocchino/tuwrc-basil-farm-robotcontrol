# Implementation plan: point cloud to stem grasp

The updated target process is in
[the live plant harvest plan](live_plant_harvest_plan.md). It supersedes this
plan's below-any-node selection rule with above-second-node selection and
adds station travel, fresh acquisition, and a contact zone behind the tips.

Date: 2026-12-05. Branch: `codex/stem-cutpoint-grasp-plan`, based on current
`main` at `e9b3631`. The first implementation is now available on this branch.
See [usage and validation](stem_grasp_usage.md) for what runs, commands,
recorded-cloud results, and remaining limitations. No hardware was moved.

## Goal and scope

Given a plant point cloud, select an observed stem segment below a leaf node,
generate a reachable gripper pose at its centreline, move the rail and arm
to that pose, and close the gripper. Any suitable visible stem segment below
a leaf node is acceptable for this first version. Harvest optimisation,
biological readiness, learned policies, and a separate cutting stage are
outside this version.

Camera mounting and calibration work are being handled separately and are
excluded from this implementation plan. Consume their eventual transforms
and readiness information as inputs. Use recorded clouds and mock execution
to develop the software in the meantime. Do not change calibration values,
joint origins, or measured limits as part of this work.

## Baseline code at branch creation

- `origin/perception/machine-vision-support` has `machine_vision` modules:
  `pcl_multi_capture.py` for TF/ICP cloud fusion, `pcl_segmentation.py` for
  PCA-based stem/leaf labels, and fixed-view scan scripts. These are not on
  current `main`. Port the relevant perception functions selectively; do
  not merge its older robot description, gripper limits, or calibration.
- `src/robot_control/lerobot_gui/lerobot_gui/joint_state_gui.py` already
  turns a requested pose into an IK solution, then sends endpoint goals.
  This is useful interface reference, but endpoint IK does not establish a
  collision-free path to the target.
- MoveIt already provides the `arm` group (`world` to `tcp`, including the
  rail), a separate `gripper` group, and controller configuration.
- Existing motion examples demonstrate action clients and open/close jaw
  values. `leaf_pick_imitation.py` uses fixed joint poses, not cloud targets.
- `src/shared/tuwrc_interfaces/` currently contains only a README. There is
  no implemented target or task-status contract yet.

## Geometry needed by the software

Depth supplies plant geometry in the cloud's coordinate system. Motion also
requires robot kinematics, the gripper contact point and orientation, and a
known transform from the cloud frame to `world`. A cloud does not encode
joint locations or the gripper's size. An XYZ surface point also differs
from the centre of the stem that should lie between the jaws.

Use the existing sources rather than inventing a new geometry model:

| Source | Use and current limitation |
| --- | --- |
| `docs/farm_layout.yaml` | Measured pipe/frame/hole dimensions; some placement values are still null and this file is not loaded by bringup. |
| `docs/farm_coordinate_system.md` | Proposed bench/pipe/plant frame convention; some statements describe a future implementation. |
| `src/shared/lerobot_description/urdf/farm.xacro` | Current farm scene uses some measured dimensions and a fixed world placement; it has visuals, not collision geometry. |
| `src/shared/lerobot_description/urdf/so101_base.xacro` | Current arm, rail, jaws, and `tcp`; rail mount offsets are documented as provisional. |
| MoveIt SRDF, joint limits, and controller YAML | Planning groups, limits, and execution wiring to preserve. |

Offline stem selection can work entirely in a declared dataset frame. A
full farm model is not a prerequisite for that milestone. Robot execution
requires a verified cloud-to-world relationship and suitable obstacle
geometry. RViz visuals alone do not add obstacles to MoveIt's planning scene.

## 1. Establish reproducible offline inputs

Owner: Perception. Proposed package:
`src/perception/tuwrc_stem_targets/`, with ROS-independent processing functions
and a thin ROS wrapper. Reuse tested functions from the perception branch
and declare actual NumPy/Open3D/ROS dependencies.

- Load PLY while preserving RGB; reject empty, nonfinite, or unsupported
  inputs. Read local inputs from `data/point_clouds/`; never rewrite them.
- Add a tracked dataset manifest with filenames and hashes, explicit
  `units`, `frame_id`, `up_axis`, ROI, and transform/provenance status.
  Leave unknown fields unset. Numerical ranges are not evidence of metres
  or a `world` frame. Require declared units and up direction for detection.
- Work on the five unique exports. Cloud1/Cloud4 and Cloud2/Cloud3 are
  byte-identical; preserve the originals but evaluate each pair only once.
  Their capture independence is unknown, so do not claim a held-out test set.
- Inspect clouds with stem labels, fitted centreline, estimated nodes, and
  proposed poses overlaid. Record manually checked node positions and
  acceptable stem intervals in small tracked annotation files, not in PLY.
- Save results, parameters, debug previews, and rejection reasons to
  `artifacts/stem_grasp/`. No ROS or hardware should be needed to run the
  detector's core functions.

Acceptance: every unique cloud either produces an inspectable result or a
specific rejection; no file silently inherits a frame or scale.

## 2. Extract a stem and find a leaf node

Owner: Perception, in `tuwrc_stem_targets`.

1. Apply a plant ROI, modest voxel downsampling, and outlier removal.
   Preserve thin stems: tune resolution from the actual clouds rather than
   assuming the old segmenter's defaults will retain them. Remove table,
   pipe, and pot regions when present; use RGB as supporting evidence only.
2. Reuse local PCA linearity/planarity as an initial label. The old code
   keeps one largest, near-vertical stem cluster; extend it to connected
   stem paths so inclined stems and branches are not automatically lost.
3. Fit a robust local centreline/skeleton and estimate tangent, radius, and
   uncertainty. Use supported observed segments and avoid bridging large
   gaps through occluded foliage. Partial cylinder visibility may leave
   radius or centre position uncertain; reject rather than fabricate it.
4. Identify leaf/petiole clusters attached to the stem. Project their
   attachment points onto the centreline and merge nearby attachments into
   candidate leaf nodes. Distinguish an attachment from two surfaces merely
   overlapping in a projection. Record support and confidence.
5. For the first baseline, allow a manually annotated node to drive the
   downstream pipeline while automatic attachment detection is developed.
   Label this mode explicitly; automatic mode must return `no_node` when
   the cloud does not show enough evidence.

Acceptance: overlays show a supported stem and a leaf node; synthetic
branched/inclined stems and supplied annotations exercise the logic. A
hand-picked node is never reported as an automatic detection.

## 3. Select the cutting point and generate grasp candidates

Owner: Perception, with the current tool model supplied by Robot Control.

- Follow the stem centreline downward from a detected node, using the
  declared up direction to choose the sign. Search a configurable interval
  below it; 10–30 mm is an initial tuning range, not a validated clearance.
  Use distance along the stem, not subtraction from world Z alone.
- Require a visible, sufficiently long segment between nearby nodes, with
  enough clearance for the entire jaw contact region. Reject gaps,
  ambiguous branch junctions, leaf interference, and stems wider than the
  usable jaw opening. A below-node position by itself is insufficient.
- Place the target at the estimated stem centreline, not a surface sample.
  Estimate approach and jaw-closing directions from the stem tangent and
  local free space. Generate several orientations around the stem and map
  those axes into the actual `tcp` frame from the URDF.
- Use one centreline location for both the provisional cutting point and
  grasp centre in this version. Express it as a full `PoseStamped`, with a
  pre-grasp pose offset backwards along the selected approach direction.
- Rank candidates by observed support, distance below the node, clearance,
  and reachable approach. Keep alternatives for the planner. Return an
  explicit failure when none pass; never fall back to an arbitrary cloud
  point.

Acceptance: selected points lie on supported stem intervals below an
annotated/detected node; pose axes, jaw envelopes, and pre-grasp offsets are
visible in the debug output. Initial positional error target: within 5 mm
of a manually accepted centreline location, subject to cloud resolution.
This target is an offline development criterion, not a hardware accuracy claim.

## 4. Add a shared target and execution contract

Owner: Shared System. Turn `src/shared/tuwrc_interfaces/` into a real ROS 2
interface package, retaining its README and documenting consumer semantics.

- Define `StemGraspTarget` with a common frame/capture header, target ID,
  source file/hash or scan ID, cutting/grasp pose, pre-grasp pose, stem
  tangent, diameter, uncertainty/confidence, and selection mode.
- Add a `GraspStem` action carrying a selected target. Feedback names the
  current stage; result separates target rejection, planning failure,
  motion failure, closure commanded, and externally confirmed grasp.
- A replay node publishes a recorded cloud plus target/debug markers. Keep
  replay in a dataset frame unless a documented transform is provided.
  A synthetic placement in a mock scene must be labelled as such.
- Transform target poses into `world` using the applicable capture-time
  transform. Reject missing transforms and stale live targets. A replay
  timestamp is not the historical scan time; archived inputs remain
  restricted to offline/mock use unless explicitly revalidated.

Acceptance: recorded targets feed mock consumers without hardware, and
missing frame/units/transform information produces a clear rejection.

## 5. Plan a collision-aware rail and arm motion

Owner: Robot Control. Proposed package:
`src/robot_control/tuwrc_stem_grasp_planner/`.

- Consume candidates through the shared contract. Use MoveIt's planning
  interfaces and execution manager, not the GUI's direct IK-to-endpoint
  path. Reuse the `arm` group and existing controller action names.
- Populate the planning scene with relevant pipe/frame/table obstacles,
  using documented dimensions and explicit placement. Reconcile the YAML
  and current xacro values rather than creating a third set of dimensions.
  Add observed non-target plant obstacles where the cloud supports them.
  Unknown space must not automatically count as free approach space.
- Validate the current robot state, rail range, self-collision, open-jaw
  clearance, IK, and the complete trajectory. Test multiple approach
  orientations because rail motion plus five arm joints do not guarantee
  every arbitrary six-dimensional pose is reachable.
- Plan to the pre-grasp with the jaw open. Check that the selected
  Cartesian approach is fully achievable; reject partial paths or joint
  jumps. Keep rail motion coordinated with the arm during planned motion;
  prefer holding the rail fixed for the final approach.
- Confirm MoveIt dispatches the arm and rail trajectories consistently to
  `/six_motor_controller/follow_joint_trajectory` and
  `/rail_controller/follow_joint_trajectory`. Preserve the jaw opening
  while arm trajectories run; test joint subsets and timing with both mocks.
- During final contact allow only the intended jaw-to-target-stem contact,
  through a narrowly scoped planning-scene update. Do not remove all plant
  obstacles or disable broad collision checks to obtain a plan.

Acceptance: mock execution reaches a candidate pose within a configurable
tolerance (initially 5 mm and 5 degrees), with the full approach checked;
unreachable and obstructed targets fail without sending movement goals.

## 6. Execute the final approach and jaw closure

Owner: Manipulation. Proposed package:
`src/manipulation/tuwrc_stem_grasp/`, hosting the `GraspStem` action server
and coordinating the planner.

Sequence: validate target and current state → open jaws → execute planned
pre-grasp motion → execute the checked slow final approach → check arrival
→ close jaws → report outcome. Retreat along a checked path when requested;
keep the jaws closed until release is requested.

- Joint `6` is metres of travel per jaw, not radians or total gap. Respect
  the model's 0–0.017 m per-jaw range and use a configurable opening and
  closure policy suitable for the estimated stem diameter.
- Keep existing hardware readiness requirements intact. The separately
  supplied readiness information is a prerequisite for hardware execution;
  do not bypass the driver's current jaw interlock in mock-to-real code.
- Default new commands to detection/plan-only. Provide explicit mock
  execution and explicit hardware execution modes, never starting motion
  merely because a cloud or target arrived.
- Check action results, fresh joint feedback, and tool arrival before
  closing. Propagate cancellation to active arm and rail goals. A failure
  must not automatically trigger closure or an unchecked return motion.
- Controller success and a closed-jaw reading do not prove a stem is held.
  Report `closure_commanded` separately from `grasp_verified`; use operator
  confirmation first and add suitable visual/contact evidence when available.

Acceptance: the mock sequence completes, keeps units consistent, and handles
missing feedback, rejected goals, failed approach, timeout, and cancellation
without advancing to the next stage.

## Delivery order and verification

1. Offline detector, annotations, and result overlays on unique supplied
   clouds; allow annotated-node mode to unblock downstream work.
2. Automatic node detection and below-node target selection with confidence
   and rejection reasons.
3. Shared interfaces and replay adapter, then mock planning with obstacle
   geometry and reachable/unreachable examples.
4. Mock approach/closure integration, then opt-in hardware integration once
   separately provided readiness inputs are available.

For the later code changes, add meaningful pure-function tests with small
synthetic clouds: missing stems/nodes, oblique stems, false attachments,
occlusion, scale/frame errors, noisy thin stems, and jaw clearance. Validate
pose transforms against known synthetic transforms. Test controller dispatch
and cancellation in ROS mock mode. Keep private datasets out of CI; use
synthetic fixtures in Git and run local dataset regression separately.

Run the four existing offline contract checks documented in
`CONTRIBUTING.md` after implementation, build with `colcon` on Ubuntu/Jazzy
or Docker, and smoke-test view mode. Hardware validation is a separate
physical run; this plan makes no claim that recorded clouds are current
observations of the bench or that hardware grasping has been demonstrated.
