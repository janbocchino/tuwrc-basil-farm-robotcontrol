"""Nominal plant locations from documented holes and the current expanded URDF."""
import numpy as np
from .scene import farm_primitives
from tuwrc_stem_targets.geometry import grasp_rotation, pose, unit


def station_table(urdf, layout, settings):
    pipes = [(dims, matrix) for kind, dims, matrix in farm_primitives(urdf)
             if kind == 'cylinder' and dims[0] > .5]
    if len(pipes) != 1:
        raise ValueError('Expected exactly one farm pipe in the current model')
    (length, radius), transform = pipes[0]
    if not np.isclose(length, layout['pipe']['length_mm']*.001, atol=.001):
        raise ValueError('Documented and model pipe lengths disagree')
    axis = transform[:3, 2].copy()
    if axis[0] < 0:
        axis *= -1
    up = np.array([0., 0, 1])
    crown = unit(up-axis*np.dot(up, axis))*radius
    black = transform[:3, 3]-axis*length/2
    stations = {}
    for row in layout['holes']['holders']:
        distance = row['x_from_black_cap_mm']*.001
        if not 0 <= distance <= length:
            raise ValueError('Hole offset lies beyond the pipe')
        plant = black+axis*distance+crown+unit(crown)*layout['cup']['rim_above_tube_mm']*.001
        views = []
        for offset in settings['view_offsets_m']:
            look = plant+up*settings['look_height_m']
            observer = look+np.array(offset, dtype=float)
            rotation = grasp_rotation(up, unit(look-observer))
            views.append(pose(observer, rotation))
        stations[f'plant_{row["id"]:02d}'] = dict(
            plant=plant.tolist(), views=views,
            roi_min=(plant+np.array(settings['roi_min_offset_m'])).tolist(),
            roi_max=(plant+np.array(settings['roi_max_offset_m'])).tolist(),
            provenance='documented hole offsets + current URDF; provisional world placement')
    return stations
