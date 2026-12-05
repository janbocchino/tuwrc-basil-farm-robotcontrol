# Recorded-cloud stem targeting (v2)

For the connected station/camera workflow, see [live harvest usage](live_harvest_usage.md).
The current target is 5 mm above the second node from the top, with a grip
zone 15 mm behind the finger tips. The original below-any-node prototype
has been superseded.

## Offline reports

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-perception.txt
./tools/stem-targets --dataset all --output artifacts/live_harvest/recorded
```

Inputs remain local in `data/point_clouds/`; both inputs and generated outputs
are excluded from Git. Batch processing skips the two duplicate pairs.
Reports record ordered node hypotheses, support/uncertainty, inferred path
intervals, cutting/contact points, corresponding tip/pregrasp poses, and
explicit rejection reasons. The overlays label supported N1/N2 when available.

All five unique old clouds currently reject under the stricter rule because
the supported stem path does not establish ordered N1/N2. The historical
three-of-five detections used a different below-any-node rule. They are not
current production targets. Exit code 2 means reports contain rejections;
exit 1 means an invalid input or processing error.

For labelled offline experiments, `--node X Y Z` can be repeated to supply
node hints, including at least N1 and N2. Hints do not bypass stem support,
top/coverage, node ordering, collision, or hardware replay restrictions.

## Inspected replay

After view bringup and `./tools/stem-grasp server`, a successful current v2
report can be sent with:

```bash
./tools/stem-grasp REPORT.json --mock-world
./tools/stem-grasp REPORT.json --mock-world --mode mock --retreat
```

The first command only plans; the second explicitly executes mock motion.
`--mock-world` is synthetic placement, not registration. Recorded targets
cannot execute hardware. Never reuse v1 JSON reports for motion.

The shared target separates N1, N2, cutting point, contact poses, and tip
poses. Alternate tip positions differ with orientation while contact centres
coincide. Physical camera alignment and real grasp verification remain
external readiness inputs; simulation success is not a real-plant result.
