# Next implementation: live plant scan to node-based grasp

Date: 2026-12-05. Branch: `codex/stem-cutpoint-grasp-plan`.

This is the current target workflow. It supersedes the earlier requirement
to choose any stem point below a leaf node in `stem_cutpoint_grasp_plan.md`.
This change is a plan only; it does not change the implemented detector,
motion code, calibration, or robot geometry.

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
4. Choose an observed stem point ABOVE N2, toward N1, with configurable
   clearance from the nodes and room for the tool. Do not select a different
   node simply because its grasp is easier.
5. Convert the point into a complete gripper pose: position, approach direction,
   and jaw orientation. Put the intended contact zone 20–30 mm behind the
   finger tips onto the stem, rather than putting the tips onto that point.
6. Plan and execute a collision-checked pre-grasp and slow final approach,
   check arrival, close the jaws, confirm the grasp, and retreat with the stem.
   Actual cutting is a separate outcome unless the tool mechanically combines
   cutting and gripping and its cutting location is represented correctly.

Camera mounting and calibration remain separate work. This software consumes
their supplied transforms and readiness. Develop with the current geometry
measurements; do not silently change measurements to make planning pass.

## Gap from the code currently on this branch

| Stage | Current implementation | Required continuation |
| --- | --- | --- |
| Plant positioning | No station-level task controller | Plant ID → observation pose → planned travel |
| Acquisition | Recorded PLY input | New cloud after arrival/settling, with capture-time provenance |
| Plant structure | Local line/leaf-attachment hypotheses | Connected stem topology, visible top, ordered distinct nodes |
| Selection | Below any accepted node | Above N2 on the selected stem, below N1, with explicit clearance |
| Tool contact | Existing `tcp` at the nominal finger tips | Defined contact zone 20–30 mm behind the tips |
| Motion | Planning/action server and synthetic mock cycle tested | Wire station travel and live target acquisition into the grasp action |
| Verification | `closure_commanded` | Evidence-backed `grasp_verified`, then checked retreat |

The recorded-cloud detector is a reusable baseline. Its local attachment
hypotheses are not yet reliable proof of the first and second biological nodes.
The current raw Cloud1 identity-placement trial has no complete motion plan;
that remains a failed trial, not a production-ready result.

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
  from top downward. The clearance must be positive, remain between N1 and
  N2, and leave the full contact/tool envelope clear. Tune its value using
  inspected plant examples; the user has not specified a millimetre offset.
- Return N1, N2, the selected stem/path, cut point, support/uncertainty, and
  rejection reason. No fallback to the old below-any-node rule.
- Add small annotated node-order fixtures for evaluation. Keep recorded PLY
  data ignored and distinguish manual annotations from automatic inference.

Acceptance: upright and inclined synthetic stems, opposite leaf pairs,
multiple branches, and partially hidden tops exercise ordering. Every accepted
cut lies above N2 and below N1 along the same stem; ambiguous cases reject.

## 4. Model the requested contact zone separately from the tip

Owner: Shared System, Robot Control, and Manipulation.

- Interpret “centimetre 2–3 from the tip” as distance back along the fingers
  toward the wrist. Use a configurable contact depth of 0.020–0.030 m, with
  0.025 m as the provisional software default. This is a task setting, not a
  new measured calibration value.
- The current nominal `tcp` is at the 100 mm finger tips. Define a
  `grasp_contact` frame behind it. In the current tool convention, +TCP Z is
  forward/approach, so `tcp_T_grasp_contact` translates by negative contact
  depth along TCP Z.
- Place `grasp_contact` on the selected stem position. Compute the commanded
  tip pose using:

  `world_T_tcp = world_T_grasp_contact × inverse(tcp_T_grasp_contact)`.

  Thus, at 25 mm contact depth, the tips extend 25 mm past the stem. Do not
  implement this by moving the biological cutting point 25 mm along the stem.
- Recompute jaw-sweep checks, pre-grasp poses, contact collision exemptions,
  and FK arrival checks for this contact location. Keep existing arm/farm
  dimensions and measured joint limits unchanged.
- Represent `cut_pose` and `grasp_contact_pose` separately in the contract.
  If a blade cuts at a different location, its fixed relationship to the
  contact zone constrains both poses. Do not claim that aligning a fingertip,
  grip zone, and blade are interchangeable operations.

Acceptance: with nonzero tool rotation, synthetic tests place the stem exactly
20, 25, and 30 mm behind the tips and verify the corresponding wrist/TCP poses.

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

1. New node-selection rule, target contract, and 25 mm contact-frame tests.
2. Fresh-cloud ROS adapter and station task coordinator in mock mode.
3. Complete end-to-end mock test: choose a station, travel, receive a newly
   generated plant cloud, identify N1/N2, select above N2, place the 25 mm
   contact zone, approach, close, verify the simulated grasp, and retreat.
4. Commission on the system with supplied readiness/transforms and current
   geometry. Validate node ordering, actual contact location, collision
   clearance, and grasp success on new plants before unattended operation.

The end-to-end test must start from a cloud and station ID. A synthetic pose
derived directly from robot FK is useful for motion testing but is not proof
that the complete perception-to-grasp task works. Production release also
needs measured success/failure results on new plants, safe rescan/rejection
behaviour, and demonstrated grasp verification. No such release claim is
made by the current recorded-cloud prototype.
