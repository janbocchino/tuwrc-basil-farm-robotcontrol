"""Supported principal-stem graph with local robust median centres.

Small inferred gaps are exposed for rescan planning. They never become
observed support. This is not an implementation of the published L1 skeleton.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from .geometry import unit


def geometric_median(points):
    centre = np.median(points, axis=0)
    for _ in range(20):
        weights = 1/np.maximum(np.linalg.norm(points-centre, axis=1), .0001)
        updated = (points*weights[:, None]).sum(axis=0)/weights.sum()
        if np.linalg.norm(updated-centre) < 1e-6:
            break
        centre = updated
    return centre


def principal_path(points, up, spacing=.0025, connection=.009):
    if len(points) < 12:
        raise ValueError('insufficient_stem_support')
    pairs = cKDTree(points).query_pairs(connection, output_type='ndarray')
    rows = np.r_[pairs[:, 0], pairs[:, 1]]
    cols = np.r_[pairs[:, 1], pairs[:, 0]]
    graph = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(len(points),)*2)
    count, labels = connected_components(graph, directed=False)
    paths = []
    for label in range(count):
        cluster = points[labels == label]
        if len(cluster) < 12:
            continue
        centre = geometric_median(cluster)
        _, _, axes = np.linalg.svd(cluster-centre, full_matrices=False)
        direction = unit(axes[0])
        if np.dot(direction, up) < 0:
            direction = -direction
        if np.dot(direction, up) < .65:
            continue
        projection = (cluster-centre)@direction
        if np.ptp(projection) < .045:
            continue
        bins = np.arange(projection.min(), projection.max()+spacing, spacing)
        centres = []
        support = []
        for a in bins:
            nearby = cluster[np.abs(projection-a) <= spacing*.85]
            if len(nearby) >= 2:
                centres.append(geometric_median(nearby)); support.append(True)
            else:
                centres.append(centre+direction*a); support.append(False)
        centres = np.asarray(centres)
        # Reduce view/voxel quantisation jitter before deriving the contact
        # tangent. This smooths supported centres; gap labels stay unchanged.
        if len(centres) >= 9:
            from scipy.signal import savgol_filter
            centres = savgol_filter(centres, 9, 2, axis=0, mode='interp')
        # Reject a broad sheet/branch merge rather than calling it one stem.
        residual = np.linalg.norm(cluster-centre-projection[:, None]*direction, axis=1)
        if np.quantile(residual, .8) > .009:
            continue
        distances = np.r_[0, np.cumsum(np.linalg.norm(np.diff(centres, axis=0), axis=1))]
        paths.append(dict(points=centres, arc=distances, observed=np.array(support),
                          length=float(distances[-1]), support_points=cluster))
    paths.sort(key=lambda p: p['length'], reverse=True)
    if not paths:
        raise ValueError('insufficient_continuous_stem')
    if len(paths) > 1 and paths[1]['length'] > paths[0]['length']*.7:
        raise ValueError('ambiguous_multiple_stems')
    return paths[0]


def project(path, position):
    points = path['points']
    vectors = np.diff(points, axis=0)
    t = np.clip(np.einsum('ij,ij->i', position-points[:-1], vectors)/
                np.maximum(np.einsum('ij,ij->i', vectors, vectors), 1e-12), 0, 1)
    closest = points[:-1]+t[:, None]*vectors
    distance = np.linalg.norm(closest-position, axis=1)
    i = int(np.argmin(distance))
    return float(path['arc'][i]+t[i]*(path['arc'][i+1]-path['arc'][i])), float(distance[i])


def at_arc(path, arc):
    if not 0 <= arc <= path['arc'][-1]:
        raise ValueError('Requested point outside stem path')
    i = min(np.searchsorted(path['arc'], arc, side='right')-1, len(path['points'])-2)
    i = max(0, i)
    fraction = (arc-path['arc'][i])/max(path['arc'][i+1]-path['arc'][i], 1e-12)
    point = path['points'][i]*(1-fraction)+path['points'][i+1]*fraction
    lo, hi = max(0, i-2), min(len(path['points'])-1, i+3)
    tangent = unit(path['points'][hi]-path['points'][lo])
    return point, tangent
