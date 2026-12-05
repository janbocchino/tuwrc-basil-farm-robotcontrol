# Live plant workflow

Implemented on `codex/stem-cutpoint-grasp-plan`:

`plant ID → observation travel → settle → fresh RGB-D → node ordering →
5 mm above N2 → 15 mm contact-zone approach → close → verify → retreat`.

The connected workflow uses the actual capture/detection/action code, MoveIt,
and mock controllers in testing. No physical robot/camera was operated and
no real-plant accuracy or production-readiness claim is made.

## Complete mock demo

```bash
docker compose build robot
./tools/run --mode view
# Another terminal, without also starting a harvest server:
./tools/harvest demo
```

The demo refuses to run without mock hardware, seeds the mock home posture,
and creates its own workflow nodes. It renders new timestamped RGB-D frames
after observation/settling, then checks the actual FK contact zone against an
independent analytic plant fixture. Verification is labelled `SIMULATION ONLY`.
Fixture station overrides and narrow synthetic leaf strips are explicit;
success does not prove broad basil leaves clear the same jaw envelope.

The test covers plan-only without movement, a connected simulated grasp and
retreat, negative verification, cancellation, stale/empty input, and the
documented pipe slope. Motion-only tests are in `tests/ros_stem_grasp_smoke.py`.

## Record a short mock video

With the same mock bringup running and no separate harvest server, record one
successful cycle inside the ROS environment:

```bash
python3 tests/ros_live_harvest_smoke.py --demo-only \
  --record artifacts/live_harvest/demo/motion.json
```

Then render on a host with NumPy, SciPy, Matplotlib, and `ffmpeg`:

```bash
python3 tools/render-harvest-demo.py artifacts/live_harvest/demo/motion.json
```

The 24-second MP4 and contact still are written beside the ignored trace.
The renderer replays recorded mock joint states with current URDF meshes;
stationary planning time and motion are compressed per stage. The synthetic
thin-leaf plant is the RGB-D test fixture. A labelled severing effect illustrates
the desired cut; it is not implemented cutter actuation or contact physics.
The recorded closure, independent mock verification, and retreat are actual
workflow results. The renderer makes no ROS or hardware connection.

## Live adapters and stations

Start the normal robot bringup separately, then:

```bash
./tools/harvest server
# Another terminal: default mode ONLY plans observation travel.
./tools/harvest plant_00
```

Stations `plant_00` through `plant_04` are derived from the documented hole
offsets and current expanded farm URDF. `config/plant_stations.yaml` defines
view standoffs, look height, extra views, ROI offsets, and settling. It does
not invent new measured plant XYZ values. World placement remains provisional.
The farm cylinder/marker signs now match the documented 55 mm rise toward the
white end; measured dimensions, arm origins, limits, and calibration are unchanged.

Launch arguments `depth_topic`, `color_topic`, and `info_topic` select actual
registered/rectified streams. Defaults are `/camera/depth/image_raw`,
`/camera/color/image_raw`, and `/camera/color/camera_info`. Equal resolution,
matching optical geometry/frame IDs, valid pinhole intrinsics, and capture-time
TF are required. The adapter does not resize mismatched images or use latest-TF
fallbacks. The camera setup must supply compatible streams.

Mock execution requires simulated capture and verification providers. The
demo supplies these; a physical camera is not automatically a mock provider.

## Hardware readiness inputs

Hardware is disabled by default on both task and grasp servers. Commissioning
requires ready existing drivers, explicit `allow_hardware:=true`, compatible
RGB-D, supplied camera-to-world transforms, and `registration_verified:=true`.
Both `depth_error_bound_m` and `registration_error_bound_m` must be measured,
finite, and nonnegative. They default to -1 (unknown); mounting/calibration
work is outside this change.

An independent `/harvest/verify_grasp` provider must implement
`tuwrc_interfaces/srv/VerifyGrasp`: matching target/scan, fresh post-closure
observation, non-simulated evidence, and a positive result. The code supplies
the contract and failure handling, not a fake real-world verifier.

`./tools/harvest plant_00 --mode hardware --retreat` requests the live cycle
only after these providers/opt-ins exist. Failed verification withholds
retreat and leaves the jaw command unchanged. Resolve a failed or held grasp
before another physical task. Collection-bin placement/release is not part
of this workflow. Unconfirmed action cancellation latches the planner faulted.

## Capture, perception, and contact geometry

- The acquisition code adapts the teammate's `pcl_tsdf_capture.py`; that
  original script was not executed or modified. `rgbd.py` is ROS-independent;
  `capture_node.py` exposes serialized `/harvest/capture` transactions.
- Original depth/colour bytes, decoded float depth/RGB, camera model data,
  per-frame transforms, timestamps, union, median comparison, and metadata
  are saved under `artifacts/live_harvest/scans/`. Scan/view folders are not
  overwritten. Stale/wrong-scan inputs, camera motion, excessive skew, and
  widespread burst depth changes reject. This is not continuous plant tracking.
- Raw-view union is the primary stem input, independent of median filtering.
  Default downsampling is 0.75 mm with no radius-outlier filter. Memory and
  feature point budgets reject oversized inputs rather than dropping obstacles.
- Optional `enable_tsdf:=true` writes TSDF when a compatible Open3D build is
  installed via `requirements-tsdf.txt`. No Open3D system package was available
  on the test image architecture, so TSDF was not runtime-tested. The tested
  raw RGB-D/union path does not require Open3D.
- The v2 detector fits supported principal-stem paths using PCA hypotheses
  and robust local median centres. It merges opposite attachments into node
  levels and orders them along the path below an observed upper stem extension.
  It is not the published L1-medial algorithm or a trained botanical detector.
- Only one unambiguous principal stem is supported. Missing top/nodes,
  unsupported gaps, ambiguity, or excessive uncertainty trigger another view
  or rejection. Inferred intervals are labelled and cannot authorize a cut.
- Contact is 5 mm above N2 and below N1. Each tip pose extends 15 mm past
  its contact point along TCP +Z. Contracts check both frames; alternate tip
  positions may differ with orientation while their contact centre stays fixed.
- The current 22 mm jaw width can include node/leaf material at this cutting
  height. Open sweeps and the entire closure are collision-checked with leaves
  retained. The algorithm does not change the requested offset to obtain a plan.
- Fit/resolution and supplied depth/registration bounds contribute to an
  uncertainty gate. FK checks the contact zone more tightly than the original
  5 mm prototype. Physical total error and grasp success still need measurement.

All scan data/reports and the original PLY files remain excluded from Git
and Docker build context.

## Recorded clouds and checks

```bash
./tools/stem-targets --dataset all --output artifacts/live_harvest/recorded
.venv/bin/python -m pytest -q tests
```

With the initial settings all five unique old exports reject: they lack the
continuous stem evidence required for ordered N1/N2 selection. Historical
three-of-five results used the superseded below-any-node rule. Never reuse
v1 JSON for movement. Exit code 2 means reports contain explicit rejections.

Build with `colcon build --symlink-install` on ROS Jazzy and run the existing
model, GUI/action, camera, and runtime checks in `CONTRIBUTING.md`. The demo
and motion smoke tests require mock hardware and do not demonstrate physical
cutting. ROS message/action definitions changed; rebuild dependent packages.
