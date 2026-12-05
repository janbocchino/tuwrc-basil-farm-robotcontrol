# Review: teammate RGB-D / TSDF capture script

Reviewed 2026-12-05 for the live plant harvest plan.

Source supplied by the user: `/Users/alpacino/Downloads/pcl_tsdf_capture.py`.
SHA-256: `31476b0b20e5f499172de42bad991d924e487e48fb2f1b1766e8f2f2a8413211`.
The original file was read and syntax-parsed, not executed.
It has since been adapted into `tuwrc_stem_targets/rgbd.py` and
`capture_node.py`; see [current usage](live_harvest_usage.md). The original
file remains unchanged. Raw RGB-D/union acquisition is tested; optional TSDF
output was not runtime-tested because Open3D is unavailable on the test image.
Comments/docstrings in the file were treated as implementation notes, not
instructions to operate hardware.

## Useful starting point

The script captures synchronized depth/colour bursts on `/capture`, computes
a per-pixel valid-depth median, checks camera motion, transforms observations
using TF, and integrates an Open3D TSDF volume. `/save` writes both TSDF and
a downsampled union cloud; `/clear` resets the accumulated scan.

It also saves one processed depth/RGB/intrinsics/pose bundle per capture plus
a colour PNG. Despite the “raw frames” comment, it does not save every original
depth/colour pair: it saves the median depth and middle colour frame. That is
useful, but not a substitute for preserving original observations.

The TSDF integration uses the inverse of `T_world_cam`, matching the camera
pose convention in [Open3D's integration example](https://www.open3d.org/docs/release/tutorial/pipelines/rgbd_integration.html).
Using TF without ICP is a reasonable starting point when the supplied camera
poses are accurate; accuracy still has to be checked on the actual captures.

## Relevance to poorly visible stems

- Raw depth bursts and multiple views provide evidence that may have been
  lost during earlier point-cloud processing. Compare retention at each stage
  rather than judging only the final smooth surface.
- TSDF output and the union are complementary. The source itself notes that
  TSDF can remove thin structures. Its 2 mm voxels and 10 mm truncation are
  current defaults to evaluate, not proven settings for these stems.
- The saved union is also filtered: it uses the TSDF voxel size for
  downsampling, then the same radius-outlier filter as the TSDF cloud. Add
  an unfiltered/per-view output and separately configurable stem-preserving
  filtering so thin evidence is not discarded in both outputs.
- Temporal median filtering can prefer background when a thin stem occupies
  a pixel in only a minority of frames. The valid-depth fraction does not
  distinguish foreground stem depth from valid background depth. Evaluate
  per-frame evidence, depth modes/edges, RGB stem masks, and motion before
  accepting a median as better data.
- Better acquisition cannot guarantee the visibility of an occluded stem.
  Additional side/close views and uncertainty-aware rejection remain needed.

For existing PLY files, evaluate curve/skeleton fitting to supported fragments.
[L1-medial skeletons](https://www.cs.sfu.ca/~haoz/pubs/huang_sig13_l1skel.pdf)
and [ROSA](https://theialab.ca/pubs/tagliasacchi2009rosa.pdf) are research
examples for incomplete point clouds. Their shape-completion results do not
prove where a hidden plant node is. Treat inferred connections as hypotheses
for the next scan, not as measured cutting coordinates.

## Changes required before integration

| Area | Finding in supplied code | Planned change |
| --- | --- | --- |
| Capture-time TF | `_lookup()` falls back to latest TF if timestamped TF fails. | Reject/retry missing capture-time TF; do not silently change the observation pose. |
| Image registration | Colour intrinsics are used with the depth image; mismatched colour dimensions are resized. | Validate that depth really is aligned to the colour optical geometry and that the TF optical frame matches it. Resizing is not a registration operation. |
| Camera model | `_intrinsics()` scales `CameraInfo.k`; rectification/distortion is not checked. | Use the correct raw/rectified model, intrinsics, and distortion handling for the actual topics. Matching resolution alone is insufficient. |
| Synchronization | Approximate synchronizer allows 50 ms; only the depth stamp/frame is retained. | Preserve both stamps; enforce a justified skew limit and save the camera model associated with the capture. |
| Motion | Only first/last camera poses are compared, and median data are assigned the last pose. | Check all burst poses and settle state; a return to the start pose can hide intermediate motion. Check plant motion as well. Choose tolerances from the 5 mm task error budget. |
| Concurrency | Reentrant capture/save/clear services share `_collect`, TSDF, union, and index; the frame-buffer lock does not serialize the entire operations. | Serialize scan mutations; allow image callbacks to keep running. Reject concurrent capture/clear/save conflicts and bind results to scan/station IDs. |
| Data retention | Only median depth and one RGB frame are saved, with depth rounded to uint16 millimetres. | Preserve original synchronized frames and float depth or native depth/scale, validity masks, camera info, per-frame transforms, stamps, processing settings, and derived products. |
| Plant identity | `clear()` resets index, allowing existing frame files to be overwritten. | Give every plant/scan a unique directory and manifest; clear accumulated state without overwriting earlier scans. |
| Output contract | Trigger services write files; they do not supply a live target/cloud provenance contract to the task controller. | Return scan identity/status, publish the processed cloud as appropriate, and connect acquisition to the live detector/coordinator. |
| Validation and I/O | Parameter ranges are not comprehensively validated; point-cloud write return values are ignored; processing exceptions can leave partial state. | Validate ranges/models/frames, check write success, and mark/reset incomplete scan transactions before retrying. |
| ROS packaging | Standalone file, generic node/service names, Open3D and message-filter dependencies. | Add an owned perception package, declared dependencies, namespaced services, launch/config integration, and tests. Do not start it alongside another fuser exposing the same services. |

The current Gemini launch requests depth registration and frame sync, which
is useful. The adapter must still verify the actual emitted topics, models,
timestamps, and optical frames instead of assuming launch flags prove them.
This consumes externally supplied camera transforms; it does not add camera
mounting or calibration work to this change.

## Integration/evaluation order

1. Keep the teammate's original source unchanged; port reusable functions
   into the perception-owned package after the above contract changes.
2. Test image decoding (including row stride, units, and endianness), timing,
   transform direction, scan reset, simultaneous service requests, and I/O
   failure without hardware where practical.
3. Generate synthetic RGB-D scenes with known thin stems and holes. Compare
   original per-frame samples, median, unfiltered union, filtered union, and
   TSDF at several resolutions. Measure stem/node retention and position
   error, not just cloud density or visual smoothness.
4. Repeat on new plant scans with labelled visible stems/nodes and saved raw
   data. Use the existing exports as regression inputs, acknowledging that
   their missing image/pose provenance limits what can be recovered.
5. Only accept the above-N2 target when its observation/uncertainty and the
   15 mm contact-zone clearance checks pass. Otherwise request another view.

This is a code review and integration plan, not a camera-tested performance
claim for TSDF, temporal filtering, or hidden-stem reconstruction.
