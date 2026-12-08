# Farm coordinate system

This document records the bench/pipe/plant frame convention and measurement
procedure. The current farm xacro places the tube and hole visuals, and the
live task derives nominal station positions from that model plus the hole
offsets in `docs/farm_layout.yaml`. See [live workflow usage](live_harvest_usage.md).

The YAML is partly measured; several bench-to-world and station readings
remain null. Generic robot bringup does not read it, while the live harvest
coordinator now does. World placement remains provisional. The package/frame
design sections below describe the original plan, not completed physical
verification of those transforms.

## What the bench is

From the two overview photos:

- Two slim rails run along the front of the table. The carriage and the
  SO-101 sit on them.
- The blue tube lies behind those rails, on white printed cradles, over the
  blue sheet. A black cap at the reservoir end, a white cap at the other end.
- The plant holes are drilled along the top of the tube. The side photo shows
  about five. The pink cups are loose on the sheet, not seated in the holes.
- A second extrusion stands higher up, toward the window, with white printed
  brackets. That bar is a separate structure. This coordinate system does not
  include it.

The tube is the parent. Each hole is a child of the tube, so adding or moving
a cup is a new row in the yaml.

## Frames

```text
world
 ├── rail_link → carriage_link → base → … → tcp     existing robot
 └── bench                                      mark S on the rear rail
      └── pipe                                  tube centerline
           ├── plant_00 → plant_00_rim
           ├── plant_01 → plant_01_rim
           └── …
```

`bench` is the frame the tape measure lives in.

- Origin: mark S. Carriage against the left limit switch (`rail_joint = 0`,
  the switch the firmware calls `lm_left`). Tape on the rear rail — the rail
  closer to the tube — lined up with a carriage corner you can find again.
- +X runs along the rail toward the right switch.
- +Z is up.
- +Y points from the tube toward the rails, toward the side you stand on.
  The tube therefore has a negative Y.

The arm-side viewing direction is from positive Y toward the pipe (negative Y).
In that view, **right is world -X and left is world +X**. Firmware `lm_left` /
`lm_right` still label increasing rail travel; they are not image directions.
As corrected by the user on 2026-12-08, the black cap is on the arm-view left
and low (220 mm above the bar), and the white cap is on the right and high
(275 mm). The left overhang is 150 mm and the right is about 49 mm. The prior
description assumed the opposite cap-to-switch correspondence.

Distances along `pipe` start at the black cap and increase toward the white
cap, which runs toward **world -X and upward** in the current model. Live
station construction derives that direction from the named cap geometry,
without assuming a sign for world X. Hole IDs and their measured distances
from the black cap remain unchanged; their world coordinates follow the pipe.

The white holders slide on the aluminium extrusion, and the two ends are
different heights so the water flows. The tube pose is therefore one editable
transform, not a number baked into the robot model. The hole frames are
children of `pipe`, at the measured distances along the tube. Sliding or
tilting the tube means updating the pipe pose. All five plant frames move
with it. The hole distances stay as they are.

`plant_XX` sits at the centre of hole XX on the outer surface of the tube.
+Z points out of the hole. In the current model, a crown hole's outward normal
is perpendicular to the pipe axis and tilts with its pitch; with zero pitch
and roll it points straight up.

`plant_XX_rim` sits at the centre of the pink rim, `rim_above_tube_mm` above
`plant_XX`. That is the point a later motion would aim at. An empty hole
keeps its `plant_XX` frame and has no rim child.

## What you measure

Tools: tape, caliper, a square, masking tape. No CAD.

Park the carriage on the left switch before any X measurement, and leave it
there. Write raw tape readings into `docs/farm_layout.yaml`.

1. Confirm the carriage is against `lm_left`. Mark S as described above.
   Record which carriage corner you used. From that switch, looking toward
   the right switch, write whether the black cap or the white cap is ahead.
2. Caliper the tube diameter twice, jaws horizontal and jaws vertical, away
   from a hole. If they differ by more than 1 mm the tube is oval; keep both
   numbers. The horizontal one is used for the sideways gap, the vertical one
   for the height.
3. At the black cap, at midspan, and at the white cap, measure:
   - X from mark S to the cap face (midspan = halfway between the two faces).
   - Horizontal gap from the pipe-facing face of the rear rail to the nearest
     point on the side of the tube. Use the square so the tape stays level.
   - Vertical distance from the top of that same rear rail to the top of the
     tube.
4. Count the holes. Number them from the black cap toward the white cap,
   starting at 0. For each hole, measure X from mark S to the hole centre,
   and X along the tube from the black-cap face to the hole centre. The two
   readings differ by a constant when the tube is parallel to the rail. A
   growing difference means the tube is yawed or the tape slipped.
5. Set a square across a hole. If the hole points straight up, write `0` for
   the roll. If it leans toward the rail, write the lean in degrees as a
   positive number.
6. Caliper one drilled hole. Caliper a pink cup: rim outside diameter, and
   the body diameter that enters the hole. Seat that cup in one hole and
   measure from the tube surface beside the hole up to the top of the rim.
   Write which hole you used.

Leave `bench_in_world` alone apart from the note field. The X of mark S in
the robot `world` frame is already known: the left switch is at
`x = -0.3575` m, because the 0.715 m travel is centred on the rail model.
The sideways and vertical link into `world` is done after the frames exist,
by touching one hole. See below.

## Check before typing the numbers into code

Subtract the two end readings.

- Gap difference between the black cap and the white cap, over the tube
  length, is the yaw. Under about 5 mm of difference, treat the tube as
  parallel to the rail.
- Top-of-tube difference between the ends is the pitch. Same 5 mm rule.
- Midspan top compared with the average of the two ends is the sag. Under
  5 mm, a straight tube is enough. Over 5 mm, stop and say so. The holder
  positions would need a curve, and the first implementation does not fit one.

Hole pitch: subtract successive `x_from_black_cap_mm` values. If they agree
within 2 mm, the implementation may store a pitch. If they do not, each hole
keeps its own X. Either way the yaml stores every hole.

## How the filled sheet becomes frames

A small node reads the yaml and publishes static transforms. Proposed place:
a package `src/shared/tuwrc_farm_description/`, started from
`src/shared/tuwrc_bringup/launch/robot.launch.py` next to
`robot_state_publisher`, in both view mode and hardware mode. The yaml moves
from `docs/` into that package when the node lands. Until then it stays in
`docs/` so nothing loads a half-filled sheet.

For each station the node computes the centerline, in the bench frame:

```text
radius_h = outer_diameter_horizontal_mm / 2
radius_v = outer_diameter_vertical_mm / 2

center_x = x_from_mark_s_mm
center_y = -(gap_rail_face_to_tube_mm + radius_h)
center_z = tube_top_above_rail_mm - radius_v
```

The pipe axis is the line through the black-cap centerline and the white-cap
centerline. Yaw and pitch come from that line. Midspan is only the sag check.

Hole `i` is placed along that axis at `x_from_mark_s_mm`, then shifted by
`radius_v` out of the crown along the hole direction. With roll 0 that shift
is straight up, so the hole centre and the centerline share X and Y, and the
hole is one radius above the centerline. `plant_i_rim` is a further
`rim_above_tube_mm` along the same direction. Holes with `in_use: false` still
get a `plant_i` frame, and no rim frame.

Lengths in the yaml are millimetres. Transforms are published in metres.

RViz, fixed frame `world` once the bench link exists, otherwise `bench`:
a cylinder on `pipe`, and a short axis on every `plant_i`. That is the check
that the row count and the spacing match the tube.

## Connecting the sheet to the arm

`bench` is attached to `world` by one fixed transform.

- X is already fixed. Mark S is the left switch, `world x = -0.3575` m.
- Y and Z are the position of the rear-rail face and the rear-rail top in
  `world`. The rail mesh in `so101_base.xacro` is a placeholder box and does
  not match the two slim rails on the table, so those two numbers do not come
  from the STL.

After the frames publish, touch one hole with a pointer held in the gripper
(or read the TF of a known point on the carriage while it sits at mark S) and
write the correction into `bench_in_world`. Shift that one transform until
`plant_00` lies on the real hole. Every other hole follows.

The carriage-to-arm offsets `rail_mount_*` in `so101_base.xacro` are still the
provisional `-0.03, 0, -0.07` with no rotation. They do not move the plant
frames. They do move where the arm thinks it is. A CAD model of the printed
carriage plate is the right source for those three offsets. Measuring them
with a tape means picking the `base` link origin off the mesh, which is the
same job as the CAD.

The camera mount in the same xacro is still all zeros. It is not part of this
sheet. Plant frames are usable before that mount is measured. A camera point
in the world is not.

## What needs CAD

The pipe pose, the hole positions, and the rim height do not. The tape sheet
is the source.

CAD is worth using for two local parts, if the files already exist:

- The pink cup, if the rim and the body are easier to read off the model than
  to caliper. The seated rim height still has to be measured on the tube,
  because it depends on how far the cup drops into the hole.
- The carriage plate, for `rail_mount_*` only.

A full CAD assembly of the table is the wrong source for the rail-to-tube
distance. The cradles and the clamps are what set that distance, and the
photos are the as-built rig.

## Implementation steps, after the yaml is filled

1. Add `tuwrc_farm_description` with the node described above and a unit test
   on the centerline formula, using a fake sheet with known numbers.
2. Start it from `robot.launch.py`.
3. Show the cylinder and the hole axes in RViz and compare them with the tube.
4. Touch one hole and fill `bench_in_world`.
5. Add the tube as a MoveIt collision cylinder from the same yaml, in a
   follow-up. Collision is not required for the frames to be real.

## Out of this plan

- The overhead extrusion and its white brackets.
- Detecting a plant, or moving a frame because a leaf moved. A later node can
  publish `plant_03` → `plant_03_observed` without editing the pipe frame.
- Replacing `rail_mount_*` or the camera mount. Those stay in the robot xacro.
