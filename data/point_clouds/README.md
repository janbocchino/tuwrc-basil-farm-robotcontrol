# Local point-cloud inputs

Seven supplied PLY files were copied here from
`/Users/alpacino/Downloads/Point Clouds` on 2026-12-05. The PLY files remain
local and are excluded by the repository `.gitignore`. Keep original names;
do not force-add the data to Git. Generated reports and previews should go to
the ignored `artifacts/stem_grasp/` directory.

Each file is ASCII PLY with XYZ float coordinates and RGB byte colours.
All declared vertex counts match the data and all XYZ values are finite.
The headers do not record units, frame, capture time, gravity direction,
registration transforms, or whether CloudCompare changed the coordinates.
Do not treat these exports as robot-world coordinates without provenance.

| File | Vertices | Relationship |
| --- | ---: | --- |
| fused - Cloud.ply | 131,703 | Unique |
| fused - Cloud1.ply | 47,273 | Identical to Cloud4 |
| fused - Cloud2.ply | 94,235 | Identical to Cloud3 |
| fused - Cloud3.ply | 94,235 | Identical to Cloud2 |
| fused - Cloud4.ply | 47,273 | Identical to Cloud1 |
| fused - Cloud5.ply | 33,355 | Unique |
| fused - Cloud7.ply | 101,954 | Unique |

These are five unique exports, not necessarily five independent plants or
captures. Do not merge them or split them into independent evaluation groups
until their relationship is known. Every copied file was SHA-256 verified
against its source.

## SHA-256

```text
7669a041de26a1549544ba3e9771934de4695c1a50c8a22759e301a92ab7d0be  fused - Cloud.ply
03aa8f7173f9f8a7a76db5bf8663e28da52b2092b5684e04bcf9ec9a57b37098  fused - Cloud1.ply
36de57b55c2aa7780d3c530d31709fa6506bf806cb66515a7dfce54c42abf49f  fused - Cloud2.ply
36de57b55c2aa7780d3c530d31709fa6506bf806cb66515a7dfce54c42abf49f  fused - Cloud3.ply
03aa8f7173f9f8a7a76db5bf8663e28da52b2092b5684e04bcf9ec9a57b37098  fused - Cloud4.ply
2c5346c2c02d74b412fd99074368a9c0e3dc5aa389e7c668023b384004ab16e1  fused - Cloud5.ply
6de0e850867425f9c51c89fad6366fc9972a59a95068d78f958c93e1a8576b64  fused - Cloud7.ply
```

After another clone, populate this folder from the original dataset or an
agreed external copy. The files are intentionally unavailable from Git.
For the planned processing pipeline, see
[the implementation plan](../../docs/stem_cutpoint_grasp_plan.md).
