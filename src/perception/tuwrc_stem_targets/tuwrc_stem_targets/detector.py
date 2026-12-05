"""Conservative geometric baseline: linear stem segments and leaf attachments.

PCA features follow the existing perception branch's segmenter. This version
keeps multiple inclined segments and requires a nearby leaf attachment before
selecting a point. It is a heuristic, not a trained botanical node detector.
"""
from __future__ import annotations

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .cloud_io import voxel_downsample
from .geometry import grasp_rotation, jaw_collision, pose, unit

DEFAULTS = dict(voxel_m=0.001, feature_radius_m=0.009, linearity=0.60,
                verticality=0.65, connectivity_m=0.006, min_stem_length_m=0.025,
                min_stem_points=10, stem_radius_max_m=0.006,
                leaf_extent_m=0.012, attachment_distance_m=0.006,
                below_node_m=[0.018, 0.024, 0.030], pregrasp_distance_m=0.050,
                jaw_opening_m=0.017, clearance_margin_m=0.001,
                min_leaf_points=15, min_confidence=0.45)


def components(points, distance):
    if not len(points):
        return []
    pairs = cKDTree(points).query_pairs(distance, output_type='ndarray')
    if len(pairs):
        row = np.r_[pairs[:, 0], pairs[:, 1]]
        col = np.r_[pairs[:, 1], pairs[:, 0]]
        graph = coo_matrix((np.ones(len(row)), (row, col)), shape=(len(points),)*2)
    else:
        graph = coo_matrix((len(points),)*2)
    count, labels = connected_components(graph, directed=False)
    return [np.flatnonzero(labels == i) for i in range(count)]


def features(points, radius):
    """Fixed-size neighbourhoods bound memory on dense recorded clouds."""
    k = min(128, len(points))
    distance, index = cKDTree(points).query(points, k=k)
    if k < 6:
        return np.zeros(len(points)), np.zeros((len(points), 3)), np.zeros(len(points))
    neighbours = points[index]
    valid = distance <= radius
    count = valid.sum(axis=1)
    mean = (neighbours * valid[..., None]).sum(axis=1) / count[:, None]
    centred = (neighbours - mean[:, None]) * valid[..., None]
    covariance = np.einsum('nki,nkj->nij', centred, centred) / count[:, None, None]
    eigen, axes = np.linalg.eigh(covariance)
    largest = np.maximum(eigen[:, 2], 1e-12)
    linearity = (eigen[:, 2] - eigen[:, 1]) / largest
    planarity = (eigen[:, 1] - eigen[:, 0]) / largest
    linearity[count < 6] = 0
    return linearity, axes[:, :, 2], planarity


def fit_segment(points, up):
    origin = np.mean(points, axis=0)
    _, _, axes = np.linalg.svd(points-origin, full_matrices=False)
    tangent = axes[0]
    if np.dot(tangent, up) < 0:
        tangent = -tangent
    axial = (points-origin) @ tangent
    return origin, tangent, float(axial.min()), float(axial.max())


def validate_config(config):
    if config.get('units') not in ('m', 'mm') or not config.get('frame_id'):
        raise ValueError('Explicit units (m/mm) and frame_id are required')
    up = unit(config.get('up_axis', []))
    cfg = {**DEFAULTS, **config}
    for key in ('voxel_m', 'feature_radius_m', 'connectivity_m', 'min_stem_length_m',
                'stem_radius_max_m', 'leaf_extent_m', 'attachment_distance_m',
                'pregrasp_distance_m'):
        if not np.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'{key} must be positive')
    if not 0 < cfg['jaw_opening_m'] <= 0.017:
        raise ValueError('jaw_opening_m is per-jaw travel in (0, 0.017]')
    if not np.isfinite(cfg['clearance_margin_m']) or cfg['clearance_margin_m'] < 0:
        raise ValueError('clearance_margin_m must be nonnegative')
    for key in ('linearity', 'verticality', 'min_confidence'):
        if not 0 < cfg[key] <= 1:
            raise ValueError(f'{key} must lie in (0, 1]')
    if not cfg['below_node_m'] or any(not np.isfinite(v) or v <= 0 for v in cfg['below_node_m']):
        raise ValueError('below_node_m must contain positive distances')
    return cfg, up


def detect(xyz, rgb, config):
    cfg, up = validate_config(config)
    xyz = np.asarray(xyz, dtype=float)
    rgb = np.asarray(rgb, dtype=float)
    if (xyz.ndim != 2 or xyz.shape[1] != 3 or rgb.shape != xyz.shape
            or not np.isfinite(xyz).all() or not np.isfinite(rgb).all()):
        raise ValueError('Expected finite Nx3 XYZ and matching RGB')
    xyz = xyz * (0.001 if cfg['units'] == 'mm' else 1)
    observed_xyz = xyz
    if 'roi_m' in cfg:
        roi = np.asarray(cfg['roi_m'], dtype=float)
        if roi.shape != (2, 3) or not np.isfinite(roi).all() or np.any(roi[0] >= roi[1]):
            raise ValueError('roi_m must contain ordered min/max XYZ in metres')
        keep = np.all((xyz >= roi[0]) & (xyz <= roi[1]), axis=1)
        xyz, rgb = xyz[keep], rgb[keep]
    result = dict(schema_version=1, status='no_stem', frame_id=cfg['frame_id'], units='m',
                  replay=True, registration_verified=False, candidates=[], nodes=[],
                  rejections={},
                  selection_mode='annotated' if cfg.get('node_hints_m') else 'automatic',
                  parameters={k: cfg[k] for k in DEFAULTS},
                  warnings=['Heuristic attachment detection requires visual inspection.',
                            'Observed-cloud clearance does not establish free space behind occlusions.'])
    if len(xyz) < 20:
        result['reason'] = 'Too few plant points in ROI'
        return result, dict(xyz=xyz, rgb=rgb, stem=np.zeros(len(xyz), dtype=bool), segments=[])
    points, colours = voxel_downsample(xyz, rgb, cfg['voxel_m'])
    linearity, principal, planarity = features(points, cfg['feature_radius_m'])
    stem = (linearity >= cfg['linearity']) & (np.abs(principal @ up) >= cfg['verticality'])
    debug = dict(xyz=points, rgb=colours, stem=stem, segments=[])
    node_keys, cut_keys = set(), set()
    def reject(reason):
        result['rejections'][reason] = result['rejections'].get(reason, 0)+1
    for indices in sorted(components(points[stem], cfg['connectivity_m']), key=len, reverse=True):
        if len(indices) < cfg['min_stem_points']:
            continue
        segment_points = points[stem][indices]
        origin, tangent, low, high = fit_segment(segment_points, up)
        if high-low < cfg['min_stem_length_m'] or np.dot(tangent, up) < cfg['verticality']:
            continue
        if any(np.linalg.norm(np.cross(origin-s[0], tangent)) < 0.004
               and abs(np.dot(tangent, s[1])) > .98
               and low <= np.dot(s[0]-origin, tangent) <= high for s in debug['segments']):
            continue
        debug['segments'].append((origin, tangent, low, high))
        axial = (points-origin) @ tangent
        radial = np.linalg.norm(points-origin-axial[:, None]*tangent, axis=1)
        core = radial <= cfg['stem_radius_max_m']
        result['status'] = 'no_node'
        attachments = []
        if cfg.get('node_hints_m'):
            for hint in cfg['node_hints_m']:
                h = np.asarray(hint, dtype=float)
                if h.shape != (3,) or not np.isfinite(h).all():
                    raise ValueError('node_hints_m requires finite XYZ points')
                a = np.dot(h-origin, tangent)
                if np.linalg.norm(np.cross(h-origin, tangent)) <= .012 and low <= a <= high+.015:
                    attachments.append((float(a), 1.0, 'annotated'))
        else:
            # Separate off-axis foliage before finding spatially connected leaves.
            leaf_mask = ((radial > cfg['stem_radius_max_m']) & (radial < .065)
                         & (axial >= low-.01) & (axial <= high+.02))
            leaf_indices = np.flatnonzero(leaf_mask)
            for group in components(points[leaf_mask], cfg['connectivity_m']):
                if len(group) < cfg['min_leaf_points']:
                    continue
                ids = leaf_indices[group]
                if np.quantile(radial[ids], .9) < cfg['leaf_extent_m']:
                    continue
                near = ids[radial[ids] <= cfg['stem_radius_max_m'] + cfg['attachment_distance_m']]
                if len(near) < 3 or np.mean(planarity[ids] > .2) < .25:
                    continue
                a = float(np.median(axial[near]))
                # Require observed continuity from the leaf attachment to stem points.
                nearest = cKDTree(segment_points).query(points[near])[0]
                if nearest.min() > cfg['attachment_distance_m'] + cfg['voxel_m']:
                    continue
                confidence = min(.90, .45 + .3*np.mean(planarity[ids] > .2)
                                 + .15*min(1, len(near)/15))
                attachments.append((a, float(confidence), 'automatic'))
        for node_a, confidence, mode in sorted(attachments):
            node = origin + tangent*node_a
            node_key = tuple(np.round(node/.008).astype(int))
            if node_key not in node_keys:
                result['nodes'].append(dict(position=node.tolist(), confidence=confidence, mode=mode))
                node_keys.add(node_key)
            for below in cfg['below_node_m']:
                cut_a = node_a-below
                if not low+.006 <= cut_a <= high-.006:
                    reject('below_node_outside_observed_segment')
                    continue
                point = origin + tangent*cut_a
                # Every 3 mm of a 16 mm contact interval must have observed core support.
                samples = point + np.linspace(-.008, .008, 7)[:, None]*tangent
                if np.max(cKDTree(segment_points).query(samples)[0]) > cfg['stem_radius_max_m']:
                    reject('insufficient_contact_interval_support')
                    continue
                local_core = core & (np.abs(axial-cut_a) < .006)
                if np.count_nonzero(local_core) < 6:
                    reject('too_few_local_stem_points')
                    continue
                # Linear PCA can label the boundary of a broad leaf as a stem.
                # A planar sheet alongside the whole grasp interval is evidence
                # against a cylindrical stem, even when open jaws could clear it.
                side_sheet = ((np.abs(axial-cut_a) < .008)
                              & (radial > cfg['stem_radius_max_m']) & (radial < .016))
                if (np.count_nonzero(side_sheet) > np.count_nonzero(local_core)*1.25
                        or (np.count_nonzero(side_sheet) > np.count_nonzero(local_core)*.6
                            and np.median(planarity[local_core]) > .25)):
                    reject('leaf_edge_or_broad_surface')
                    continue
                radius = float(np.quantile(radial[local_core], .8))
                if 2*radius > 2*cfg['jaw_opening_m'] or confidence < cfg['min_confidence']:
                    continue
                key = tuple(np.round(point/.004).astype(int))
                if key in cut_keys:
                    continue
                poses = []
                # Classification uses a plant ROI, but points outside that ROI
                # must still obstruct the tool's sweep.
                sweep_cloud = observed_xyz[np.linalg.norm(observed_xyz-point, axis=1) < .18]
                seed = unit(np.cross(tangent, [1, 0, 0] if abs(tangent[0]) < .8 else [0, 1, 0]))
                second = np.cross(tangent, seed)
                for angle in np.linspace(0, 2*np.pi, 12, endpoint=False):
                    approach = seed*np.cos(angle) + second*np.sin(angle)
                    rotation = grasp_rotation(tangent, approach)
                    clear = all(not jaw_collision(sweep_cloud, point-approach*d, rotation,
                                                  cfg['jaw_opening_m'], cfg['clearance_margin_m'])
                                for d in np.linspace(0, cfg['pregrasp_distance_m'], 12))
                    if clear:
                        poses.append(dict(grasp=pose(point, rotation),
                                          pregrasp=pose(point-approach*cfg['pregrasp_distance_m'], rotation)))
                if poses:
                    result['candidates'].append(dict(id=f'stem-{len(result["candidates"]):03d}',
                        point=point.tolist(), node=node.tolist(), tangent=tangent.tolist(),
                        diameter_m=2*radius, below_node_m=below, confidence=confidence,
                        jaw_opening_m=cfg['jaw_opening_m'], poses=poses,
                        clearance='observed_jaw_sweep_only', selection_mode=mode))
                    cut_keys.add(key)
                else:
                    reject('observed_jaw_sweep_collision')
    if result['candidates']:
        result['candidates'].sort(key=lambda c: (-c['confidence'], c['below_node_m']))
        result.update(status='ok', reason='Provisional stem grasp candidates found')
    else:
        if result['nodes']:
            result['status'] = 'no_clear_grasp'
        result['reason'] = {'no_stem': 'No sufficiently supported stem segment',
                            'no_node': 'No supported leaf attachment; annotate a node or improve ROI',
                            'no_clear_grasp': 'No supported below-node segment with observed jaw clearance'}[result['status']]
    return result, debug
