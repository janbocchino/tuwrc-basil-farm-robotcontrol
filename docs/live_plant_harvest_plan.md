# Next implementation: live plant scan to node-based grasp

Date: 2026-12-05. Branch: `codex/stem-cutpoint-grasp-plan`.

This is the current target workflow. It supersedes the earlier requirement
to choose any stem point below a leaf node in `stem_cutpoint_grasp_plan.md`.
The software workflow is now implemented; see
[usage, verification, and limitations](live_harvest_usage.md). Physical camera
readiness and real-plant validation remain separate. This document records
the design requirements rather than claiming production readiness.

## Requested production sequence

1. Select the plant/station by ID and move the rail/arm to its configured
   observation pose. The station coordinate locates the plant approximately;
   the plant's actual stem and leaves are detected afresh each cycle.
2. Stop and settle, then acquire a new registered RGB/depth point cloud of
   that plant. Use additional views if the top, nodes, or approach corridor
   are occluded; one view is enough only when it contains sufficient evidence.
3. Identify the selected stem's top and leaf nodes. Count distinct node levels
   down that stem from the top: N1, then N2. Opposite leaves attached at one
   level count as one node; an apical growth tip is not itself a leaf node.
4. Choose an observed stem point 5 mm ABOVE N2 along the stem, toward N1,
   with room for the tool. Keep the requested offset configurable, default
   `above_node_clearance_m: 0.005`. Do not silently change the offset or choose
   a different node simply because its grasp is easier.
5. Convert the point into a complete gripper pose: position, approach direction,
   and jaw orientation. Put the intended contact zone 15 mm behind the
   finger tips onto the stem, rather than putting the tips onto that point.
6. Plan and execute a collision-checked pre-grasp and slow final approach,
   check arrival, close the jaws, confirm the grasp, and retreat with the stem.
   Actual cutting is a separate outcome unless the tool mechanically combines
   cutting and gripping and its cutting location is represented correctly.

Camera mounting and calibration remain separate work. This software consumes
their supplied transforms and readiness. Develop with the current geometry
measurements; do not silently change measurements to make planning pass.

## Baseline before this implementation

| Stage | Current implementation | Required continuation |
| --- | --- | --- |
| Plant positioning | No station-level task controller | Plant ID → observation pose → planned travel |
| Acquisition | Recorded PLY input | New cloud after arrival/settling, with capture-time provenance |
| Plant structure | Local line/leaf-attachment hypotheses | Connected stem topology, visible top, ordered distinct nodes |
| Selection | Below any accepted node | 5 mm above N2 on the selected stem, below N1 |
| Tool contact | Existing `tcp` at the nominal finger tips | Defined contact zone 15 mm behind the tips |
| Motion | Planning/action server and synthetic mock cycle tested | Wire station travel and live target acquisition into the grasp action |
| Verification | `closure_commanded` | Evidence-backed `grasp_verified`, then checked retreat |

The recorded-cloud detector is a reusable baseline. Its local attachment
hypotheses are not yet reliable proof of the first and second biological nodes.
The earlier below-node raw Cloud1 identity-placement trial had no complete
motion plan. It remains a failed historical trial, not a production result;
the new rule rejects these exports before motion when node support is missing.

## 1. Add station configuration and a task controller

Owner: Robot Control and Shared System.

- Add `config/plant_stations.yaml` with station ID, plant reference/frame,
  observation pose(s), plant ROI/envelope, and approach preferences. Reuse
  current model/doc dimensions. A station needs a reachable pose and
  orientation, not just an XYZ point.
- Where plant-hole locations can be derived from the current farm model,
  derive them once instead of maintaining another independent set of numbers.
  Keep provisional placements labelled; do not fill unknown measurements
  with invented verified values.
- The user has confirmed that documented coordinates should be reused.
  `docs/farm_layout.yaml` records five hole offsets from the black cap:
  170, 370, 570, 770, and 980 mm, plus the tube/frame dimensions. Use these
  with the current model placement to derive nominal station positions and
  candidate observation poses; no separately hand-entered plant XYZ is
  required to begin. Choose viewing direction, standoff, and arm/rail pose
  through the planner and camera view requirements.
- The YAML is not loaded by bringup and still has unset bench-to-world Y/Z
  and station readings. Its companion coordinate-system document contains
  older plan descriptions. Reconcile the docs and current farm model before
  publishing station frames. The cylinder/marker slope signs have now been
  corrected to match the higher white end on the arm-view right (-X), with
  the longer 150 mm overhang on the arm-view left (+X). Hole heights and
  station coordinates follow that cap direction; do not treat marker
  disk poses as independently verified physical measurements.
  Preserve measured dimensions and label derived world placement provisional.
- Add a `HarvestPlant` task action and coordinator. Its stages are
  `move_to_observe → settle → capture → analyse → plan_grasp → approach →
  close → verify → retreat`. Keep each stage observable and cancellable.
- Reuse MoveIt and the existing controllers for observation travel. Do not
  navigate to the plant using a fixed unchecked joint-motion script.

Acceptance: selecting two mock station IDs moves to the correct respective
observation poses; no acquisition is accepted before arrival and settling.

## 2. Acquire and process fresh clouds

Owner: Perception.

- Add a live ROS adapter around the ROS-independent processing functions.
  Subscribe to the actual camera/cloud topic and expose a capture request
  that binds cloud data to station ID and scan ID.
- Reuse the teammate's reviewed `pcl_tsdf_capture.py` as the acquisition
  starting point, after the changes in [the capture review](tsdf_capture_review.md).
  It collects synchronized colour/depth bursts, checks camera motion, saves
  frame data, and creates both TSDF and union outputs. It has not yet been
  integrated or camera-tested on this branch.
- Keep raw per-frame observations, the per-view union, and TSDF separately.
  Use the union/raw observations as primary evidence for thin stems; use
  TSDF as an additional reconstruction/background representation. Benchmark
  stem retention before selecting voxel sizes, temporal aggregation, or
  outlier filters. A smoother cloud is not necessarily a better stem cloud.
- Accept only frames captured after the settle event. Preserve original
  capture timestamps, source frames, and the transforms used for registration.
  A newly published old cloud is not a new scan.
- Transform each view at its own capture time into one fixed robot/world
  frame. For multi-view scans, move, settle, capture, and fuse with a quality
  check; do not concatenate unregistered clouds or reuse a previous plant's scan.
- Derive the ROI from the selected station. Remove known background and robot
  observations using applicable geometry/transforms, while retaining nearby
  obstacles needed for planning.
- Check coverage of the plant top, candidate nodes, and approach corridor.
  Request another view or report `insufficient_scan` when evidence is missing.
  A sparse occupied cloud alone does not establish that occluded space is free.

Acceptance: stale, out-of-order, wrong-station, and missing-TF inputs cannot
advance the task. Two consecutive plants have distinct scans and targets.

## 3. Replace arbitrary-node selection with above-N2 selection

Owner: Perception.

- Extend local stem segments into a supported connected stem graph. Identify
  the stem to harvest and trace its path from the visible top downwards.
  Initial scope is one unambiguous principal stem; ambiguous branches cause
  a rescan/rejection rather than a global height sort across different stems.
- Cluster leaf/petiole attachments into distinct node levels along that path.
  Require evidence that the top and the first two nodes are actually observed;
  two visible lower nodes are not automatically N1 and N2.
- Order nodes by distance along the stem from the top, not world Z alone.
- Select `cut_s = N2_s - above_node_clearance_m` when the path parameter grows
  from top downward, with the user-confirmed clearance of 0.005 m. Require
  this point to remain between N1 and N2 and leave the contact/tool envelope
  clear. Reject/rescan if that specific point is unsuitable; do not fall
  back to a different clearance without an explicit task-setting change.
- Return N1, N2, the selected stem/path, cut point, support/uncertainty, and
  rejection reason. No fallback to the old below-any-node rule.
- Add small annotated node-order fixtures for evaluation. Keep recorded PLY
  data ignored and distinguish manual annotations from automatic inference.

Acceptance: upright and inclined synthetic stems, opposite leaf pairs,
multiple branches, and partially hidden tops exercise ordering. Every accepted
cut lies above N2 and below N1 along the same stem; ambiguous cases reject.

### Sparse or poorly visible stems

- For existing XYZ/RGB PLY files, retain thin fragments and evaluate robust
  centreline fitting, a supported stem graph, and local cylinder/curve models
  against the current PCA baseline. Benchmark an L1-medial skeleton approach
  on annotated crops as a research candidate; it is not already implemented
  or demonstrated to work on these plants.
- Use leaf/petiole attachment locations, stem continuity, and the known plant
  base as constraints. These can suggest connections between observed
  fragments, but cannot prove a particular hidden node or exact stem position.
  Mark interpolated/completed segments as inferred rather than observed.
- Do not connect leaf boundaries into a fictitious stem merely because that
  produces a smooth skeleton. Inspect results against RGB and labelled crops,
  and include missing-stem/leaf-edge negative examples in evaluation.
- For new scans, preserve image-space RGB/depth and intrinsics/extrinsics.
  Segment stems/petioles in RGB, back-project valid depth, and combine
  independent views where available. The old PLY exports lack camera/pixel
  provenance, so this RGB-D route cannot simply be reconstructed from them.
- A candidate inferred through an unsupported gap may guide the next camera
  view; it must not by itself authorise cutting/grasping. Request a close or
  side view until the cut/contact region and node ordering have evidence.
- Track observed support, inferred intervals, node-order confidence, and
  uncertainty. The requested 5 mm cut offset requires a combined perception,
  registration, and execution error budget smaller than that clearance in
  the relevant direction. The prototype's 5 mm arrival tolerance alone does
  not establish this; measure and tighten it before physical acceptance.

References: [L1-medial skeleton paper](https://www.cs.sfu.ca/~haoz/pubs/huang_sig13_l1skel.pdf)
and [ROSA incomplete-cloud skeleton paper](https://theialab.ca/pubs/tagliasacchi2009rosa.pdf).
These motivate methods to evaluate; their general-shape results do not prove
biological node detection or millimetre cutting accuracy on this dataset.

## 4. Model the requested contact zone separately from the tip

Owner: Shared System, Robot Control, and Manipulation.

- Use the user's revised contact depth: 0.015 m back along the fingers
  toward the wrist, configurable as `grasp_contact_depth_m`. This replaces
  the earlier 20–30 mm range and 25 mm default. It is a task setting, not a
  new measured calibration value.
- The current nominal `tcp` is at the 100 mm finger tips. Define a
  `grasp_contact` frame behind it. In the current tool convention, +TCP Z is
  forward/approach, so `tcp_T_grasp_contact` translates by negative contact
  depth along TCP Z.
- Place `grasp_contact` on the selected stem position. Compute the commanded
  tip pose using:

  `world_T_tcp = world_T_grasp_contact × inverse(tcp_T_grasp_contact)`.

  Thus, at 15 mm contact depth, the tips extend 15 mm past the stem. Do not
  implement this by moving the biological cutting point 15 mm along the stem.
- Recompute jaw-sweep checks, pre-grasp poses, contact collision exemptions,
  and FK arrival checks for this contact location. Keep existing arm/farm
  dimensions and measured joint limits unchanged.
- Explicitly test the combination of 5 mm above-node cutting and the current
  jaw envelope. The model's jaw width along the stem direction is 22 mm:
  the nearby node/leaf attachments can therefore lie inside the contact
  envelope even when the centre is 5 mm above the node. The 15 mm tip-depth
  setting is along a different axis and does not resolve that interference.
  Keep leaf collisions enabled and report an unsuitable grasp when necessary.
- Represent `cut_pose` and `grasp_contact_pose` separately in the contract.
  If a blade cuts at a different location, its fixed relationship to the
  contact zone constrains both poses. Do not claim that aligning a fingertip,
  grip zone, and blade are interchangeable operations.

Acceptance: with nonzero tool rotation, synthetic tests place the stem exactly
15 mm behind the tips, verify the corresponding wrist/TCP poses, and check
the node/leaf geometry at the requested 5 mm cutting offset. Include nearby
configurable depths in tests without changing the user-selected default.

## 5. Update the contract and connect acquisition to motion

Owner: Shared System and Manipulation.

- Extend the task/target contract with station and scan IDs, original capture
  time, selected stem, ordered N1/N2 poses, selection-rule version, cut pose,
  grasp-contact pose/frame, and contact depth.
- Replace the current validator's mandatory “grasp below supplied node” test.
  Validate the cut above N2 and below N1 along the selected stem, then validate
  the separate tool/contact geometry. Changing only the detector would leave
  the current validator rejecting the new rule.
- Feed the live result directly to planning with its capture-time transform
  and obstacle/visibility evidence. Retain the replay/hardware separation.
- Distinguish capture freshness from target validity through a stopped,
  controlled task cycle. Reobserve if the plant/camera/station moves or the
  target becomes too old; avoid a fixed short timeout that expires merely
  because legitimate planning took several seconds.
- Reuse complete-path checks, alternative tool orientations, motion feedback,
  cancellation, and scene cleanup. Reacquire or report a blocked grasp if the
  selected N2 target is unreachable; do not silently choose another node.
- Verify arrival at `grasp_contact`, not just the old tip. Confirm the stem
  is held using available visual/contact evidence; use operator confirmation
  as an explicitly labelled commissioning mode until automatic verification
  is demonstrated. Closure feedback alone remains `closure_commanded`.

## Delivery order and release gate

1. Thin-stem retention/coverage evaluation on current crops and teammate
   capture outputs; retain both successful detections and explicit rejections.
2. New 5 mm above-N2 rule, target contract, and 15 mm contact-frame tests.
3. Hardened fresh-cloud ROS adapter and station task coordinator in mock mode.
4. Complete end-to-end mock test: choose a station, travel, receive a newly
   generated plant cloud, identify N1/N2, select 5 mm above N2, place the 15 mm
   contact zone, approach, close, verify the simulated grasp, and retreat.
5. Commission on the system with supplied readiness/transforms and current
   geometry. Validate node ordering, actual contact location, collision
   clearance, and grasp success on new plants before unattended operation.

The end-to-end test must start from a cloud and station ID. A synthetic pose
derived directly from robot FK is useful for motion testing but is not proof
that the complete perception-to-grasp task works. Production release also
needs measured success/failure results on new plants, safe rescan/rejection
behaviour, and demonstrated grasp verification. No such release claim is
made by the current recorded-cloud prototype.
