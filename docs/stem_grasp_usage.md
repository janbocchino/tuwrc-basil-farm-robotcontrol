# Stem grasp: implementation and usage

The next target workflow is documented in
[the live plant harvest plan](live_plant_harvest_plan.md): move to a station,
capture a fresh cloud, select 5 mm above the second node from the top, and align
a contact zone 15 mm behind the finger tips. That workflow supersedes the
selection rule below; it is not implemented by this recorded-cloud version.

This first version connects recorded PLY clouds to geometric cutting/grasp
targets and a ROS action for planned rail/arm approach and jaw closure.
It uses the current URDF/farm dimensions without changing measurements,
joint limits, servo calibration, or camera mounting.

## Offline detection

From the repository root:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-perception.txt
./tools/stem-targets --dataset all
./tools/stem-targets --dataset cloud1
```

The seven local files live in `data/point_clouds/`. The batch skips duplicate
pairs. Parameters, file hashes, assumed units/up direction, and plant ROIs
are in `config/stem_clouds.yaml`. Metres and +Z up are provisional offline
interpretations of the exports, not a verified robot transform. Use a copy
of this config with `--config path.yaml` to change those assumptions.

Each cloud produces `artifacts/stem_grasp/<key>.json` and a PNG showing
stem hypotheses (red), leaf-node hypotheses (orange), cutting/grasp points
(cyan), and a proposed approach. Exit codes: 0 = all requested clouds have
candidates; 2 = at least one has no accepted target; 1 = invalid input/error.
The JSON contains candidate poses, diameter, support score, source hash,
parameters, and rejection counts. A support score is heuristic evidence,
not an empirically calibrated probability of correct detection.

The detector uses voxel centroids, local PCA, connected line-like stem
segments, and nearby planar leaf attachments. It rejects broad leaf edges,
unsupported contact intervals, and observed jaw collisions. It does not
recognise botanical nodes with a trained model. Inspect every initial result.

To provide an explicitly annotated node while retaining automatic stem,
below-node point, and clearance checks:

```bash
# Replace XYZ with an inspected node in the declared dataset frame, in metres.
./tools/stem-targets --dataset cloud1 --node X Y Z
```

Annotated results are labelled `annotated`; they are not automatic detections.
Original clouds are never edited. Git and Docker build context exclude the
PLY files and generated results; small code/config/docs remain tracked.

## Recorded-cloud results

With the initial dataset settings, three of five unique exports have
provisional targets:

| Dataset | Result | Approximate selected point (assumed metres) |
| --- | --- | --- |
| cloud | Rejected | Insufficient supported/clear stem interval; leaf-edge hypotheses rejected |
| cloud1 | Candidate | (-0.2564, -0.3109, 0.2974) |
| cloud2 | Candidate | (-0.2561, -0.3109, 0.2971) |
| cloud5 | Candidate | See generated overlay/JSON; inspect attachment hypothesis |
| cloud7 | Rejected | Insufficient supported/clear stem interval; leaf-edge hypotheses rejected |

These are exploratory results, not labelled accuracy measurements. Duplicate
exports are not independent test samples. The raw Cloud1 target was also
submitted to MoveIt with identity mock-world placement and occupied cloud
voxels; no complete plan was found. Detection success does not imply a
reachable collision-free grasp under that provisional placement.

## Mock planning and execution

Build/start the standard ROS view environment with the updated dependencies:

```bash
docker compose build robot
./tools/run --mode view
```

The default all-zero mock posture intersects the current farm scene once its
visuals become collision objects. For mock development, initialise the arm
with the existing saved home posture before requesting a grasp:

```bash
./tools/example go_home
./tools/stem-grasp server
```

Run the client in another terminal. It defaults to plan-only:

```bash
./tools/stem-grasp artifacts/stem_grasp/cloud1.json --mock-world
```

`--mock-world` explicitly treats the recorded coordinate system as a synthetic
world placement. It does not certify registration. `--mock-translation DX DY
DZ` can move that whole synthetic cloud and all target poses together. If no
mock placement is specified, the target retains its recorded frame and the
server needs a TF into `world`.

After inspecting the target and a complete plan, mock execution is explicit:

```bash
./tools/stem-grasp artifacts/stem_grasp/cloud1.json --mock-world --mode mock --retreat
```

This command may reject the target; the initial identity placement has not
produced a complete Cloud1 plan. It never falls back to unchecked joint
waypoints. Use `--candidate N` to select another target when available.
The source PLY must match the report hash; `--cloud PATH` locates it if the
original path is unavailable. Detection/report generation can run on the
host, with planning in the bind-mounted Docker workspace.

The client publishes `/stem_grasp/cloud` and `/stem_grasp/markers` for RViz.
MoveIt publishes accepted plans to `/display_planned_path`. The server
tries the target's alternative orientations, reports planning progress,
and only executes a complete pre-grasp and final Cartesian approach.
Ctrl+C requests cancellation of active movement; failed stages do not
advance to closure or an unchecked return motion.

Native Ubuntu uses the same scripts after `tools/setup-linux --view` (or
the existing hardware profile) and `colcon build --symlink-install`.

## ROS and geometry details

- `/grasp_stem` uses `tuwrc_interfaces/action/GraspStem`; the target is
  `tuwrc_interfaces/msg/StemGraspTarget`. Callers can supply future live
  observations through this contract. The file client is replay-only;
  continuous live detection/reacquisition is not implemented in this version.
- `tuwrc_stem_targets` is ROS-independent. `tuwrc_stem_grasp_planner` owns
  MoveIt integration. `tuwrc_stem_grasp` owns the action and final sequence.
- Rail and five arm joints use MoveIt's existing `arm` chain to `tcp`.
  Jaw opening uses joint `6` and the existing arm action server.
- Farm obstacles come directly from the expanded `farm` visual primitives
  in the current URDF. No new farm dimensions or a fictitious table model
  are introduced. Hole marker disks are omitted from collision solids.
- Source cloud observations become 6 mm occupied voxels. Only the selected
  26 mm contact interval is represented separately as a stem cylinder;
  only `jaw` and `jaw_opposite` may contact that cylinder. Other scene
  collisions remain enabled. Temporary objects/contact rules are restored
  after each request. The static farm collision object remains in MoveIt.
- Approach paths must be complete, timed, within limits, and below explicit
  joint-jump thresholds. FK verifies arrival within 5 mm and 5 degrees before
  closure. Optional retreat reverses the actual approach and is rechecked
  with closed jaws before any movement begins.
- Success means `closure_commanded`, not `grasp_verified`. No contact/force
  sensor or reliable visual confirmation has been added. Unknown or occluded
  space is not represented by these occupied voxels, so software collision
  checking does not prove a physically clear scene.

Hardware is disabled unless the server is explicitly started with
`--ros-args -p allow_hardware:=true`. Even then it rejects replay targets,
unregistered/stale observations, missing obstacles, and unready jaw drivers.
Physical calibration/mounting work is outside this change. No hardware motion
was performed during implementation.

## Verification

Offline, with no ROS or private dataset required:

```bash
.venv/bin/python -m pytest -q tests/test_stem_targets.py tests/test_stem_grasp_contracts.py
python3 tests/test_model_contract.py
python3 tests/test_gui_actions_contract.py
python3 tests/test_camera_contract.py
python3 tests/test_runtime_helpers.py
```

The geometry/contract suite covers upright/inclined synthetic stems, below-node
selection, missing leaves, occluded stems, leaf-edge rejection, explicit units,
known rigid transforms, PLY validation, pose axes, stale/live target gates,
and invalid approach geometry.

In ROS Jazzy, with view bringup and the action server running:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tests/ros_stem_grasp_smoke.py
```

The smoke test refuses to run without the mock hardware node. It uses a
synthetic target derived from the current model's FK and tests plan-only
without movement, coordinated mock approach/closure/retreat, an unreachable
target, recorded-target hardware rejection, cancellation before closure,
and planning-scene cleanup. It does not assert that a real stem was grasped.

MoveIt APIs were checked against the installed Jazzy interfaces and the
upstream [Cartesian service](https://github.com/moveit/moveit_msgs/blob/ros2/srv/GetCartesianPath.srv),
[planning service](https://github.com/moveit/moveit_msgs/blob/ros2/srv/GetMotionPlan.srv), and
[execution action](https://github.com/moveit/moveit_msgs/blob/ros2/action/ExecuteTrajectory.action).
