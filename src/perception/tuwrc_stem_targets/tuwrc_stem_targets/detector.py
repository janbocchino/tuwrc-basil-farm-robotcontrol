"""Above-second-node targeting with an explicit 15 mm contact-to-tip offset."""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree
from .hypotheses import extract_hypotheses, validate_config, features
from .geometry import contact_to_tip, grasp_rotation, jaw_collision, pose, unit
from .skeleton import principal_path, project, at_arc

RULE = 'above_second_node_v1'


def detect(xyz, rgb, config):
    cfg, up = validate_config(config)
    result, debug = extract_hypotheses(xyz, rgb, cfg)
    result.update(schema_version=2, selection_rule=RULE, top_observed=False,
                  above_node_clearance_m=cfg['above_node_clearance_m'],
                  grasp_contact_depth_m=cfg['grasp_contact_depth_m'], candidates=[])
    def fail(reason):
        result.update(status=reason, reason=reason.replace('_', ' '))
        return result, debug
    points = debug['xyz']
    if result['status'] == 'point_budget_exceeded':
        return fail('point_budget_exceeded')
    if len(points) < 20:
        return fail('insufficient_scan')
    try:
        path = principal_path(points[debug['stem']], up)
    except ValueError as exc:
        return fail(str(exc))
    debug['path'] = path['points']
    result['inferred_intervals'] = [float(a) for a, good in zip(path['arc'], path['observed']) if not good]
    nodes = []
    for node in result['nodes']:
        arc, distance = project(path, np.array(node['position']))
        if distance > .010:
            continue
        point, _ = at_arc(path, arc)
        nodes.append({**node, 'position': point.tolist(), 'arc_m': arc})
    # Opposite petioles at a single stem level count as ONE node.
    merged = []
    for node in sorted(nodes, key=lambda n: n['arc_m']):
        if merged and node['arc_m']-merged[-1]['arc_m'] < .008:
            if node['confidence'] > merged[-1]['confidence']:
                merged[-1] = node
        else:
            merged.append(node)
    result['nodes'] = sorted(merged, key=lambda n: n['arc_m'], reverse=True)
    if len(merged) < 2:
        return fail('insufficient_nodes')
    n1, n2 = result['nodes'][:2]
    # A supported visible stem extension above N1 is necessary; simply seeing
    # any two lower nodes does not establish a top-down ordering.
    if path['length']-n1['arc_m'] < cfg.get('minimum_apex_extension_m', .008):
        return fail('top_not_observed')
    observed = path['observed'][path['arc'] >= n2['arc_m']-.006]
    run = maximum = 0
    for good in observed:
        run = 0 if good else run+1
        maximum = max(maximum, run)
    if maximum*.0025 > cfg.get('maximum_node_order_gap_m', .006):
        return fail('node_order_occluded')
    result['top_observed'] = True
    cut_arc = n2['arc_m']+cfg['above_node_clearance_m']
    if cut_arc >= n1['arc_m']-.003:
        return fail('no_room_above_second_node')
    point, tangent = at_arc(path, cut_arc)
    delta = points-point
    axial = delta@tangent
    radial = np.linalg.norm(delta-axial[:, None]*tangent, axis=1)
    core = (radial < cfg['stem_radius_max_m']) & (np.abs(axial) < .008)
    if core.sum() < 8:
        return fail('cut_region_unobserved')
    contact_samples = point+np.linspace(-.008, .008, 9)[:, None]*tangent
    if np.max(cKDTree(points[core]).query(contact_samples)[0]) > cfg['stem_radius_max_m']:
        return fail('cut_region_unobserved')
    # Do not mistake a broad leaf edge for a cylindrical stem.
    side = (np.abs(axial) < .008) & (radial >= cfg['stem_radius_max_m']) & (radial < .016)
    _, _, planarity = features(points, cfg['feature_radius_m'])
    if side.sum() > core.sum()*1.25 and np.median(planarity[core]) > .30:
        return fail('leaf_edge_or_blocked_contact')
    cross_section = core & (np.abs(axial) < .002)
    if cross_section.sum() < 5:
        return fail('cut_region_unobserved')
    radius = float(np.quantile(radial[cross_section], .8))
    fit_error = float(np.std(radial[cross_section])/np.sqrt(cross_section.sum()))
    uncertainty = max(cfg['voxel_m']*.7, fit_error)+max(0., cfg.get('depth_error_bound_m', 0.))
    result['position_uncertainty_m'] = uncertainty
    if uncertainty >= cfg['above_node_clearance_m']*.5:
        return fail('cut_uncertainty_too_large')
    scene = np.asarray(xyz, dtype=float)*(.001 if cfg['units'] == 'mm' else 1)
    scene = scene[np.linalg.norm(scene-point, axis=1) < .20]
    seed = unit(np.cross(tangent, [1, 0, 0] if abs(tangent[0]) < .8 else [0, 1, 0]))
    second = np.cross(tangent, seed)
    pairs = []
    angles = list(np.linspace(0, 2*np.pi, 16, endpoint=False))
    preferred = cfg.get('preferred_approach')
    if preferred is not None:
        vector = np.array(preferred)-tangent*np.dot(preferred, tangent)
        angles.insert(0, float(np.arctan2(np.dot(vector, second), np.dot(vector, seed))))
    for angle in angles:
        approach = seed*np.cos(angle)+second*np.sin(angle)
        rotation = grasp_rotation(tangent, approach)
        tip = contact_to_tip(point, rotation, cfg['grasp_contact_depth_m'])
        if all(not jaw_collision(scene, tip-approach*d, rotation, cfg['jaw_opening_m'], cfg['clearance_margin_m'])
               for d in np.linspace(0, cfg['pregrasp_distance_m'], 14)):
            pairs.append(dict(contact=pose(point, rotation), grasp=pose(tip, rotation),
                              pregrasp=pose(tip-approach*cfg['pregrasp_distance_m'], rotation)))
    if not pairs:
        return fail('no_clear_grasp')
    confidence = min(n1['confidence'], n2['confidence'])
    result['candidates'] = [dict(id='n2-cut-000', point=point.tolist(), node=n2['position'],
        first_node=n1['position'], tangent=tangent.tolist(), diameter_m=max(.001, 2*radius),
        above_node_m=cfg['above_node_clearance_m'], grasp_contact_depth_m=cfg['grasp_contact_depth_m'],
        position_uncertainty_m=uncertainty, confidence=confidence,
        jaw_opening_m=cfg['jaw_opening_m'], poses=pairs, selection_mode=result['selection_mode'],
        clearance='observed_jaw_sweep_only')]
    result.update(status='ok', reason='Observed cutting point 5 mm above N2; contact-to-tip offset applied')
    return result, debug
