"""Bounded linear samples matching the arm and rail controllers' position paths."""
import numpy as np


def joint_samples(start, names, waypoints):
    """Yield full joint dictionaries, including points between planner waypoints."""
    current = dict(start)
    if not names or len(set(names)) != len(names) or any(n not in current for n in names):
        raise ValueError('Path requires unique known joints')
    limits = np.array([.001 if n in ('rail_joint', '6') else .01 for n in names])
    previous = np.array([current[n] for n in names], dtype=float)
    if not np.isfinite(previous).all():
        raise ValueError('Nonfinite start')
    yield dict(current)
    for point in waypoints:
        target = np.asarray(point, dtype=float)
        if target.shape != previous.shape or not np.isfinite(target).all():
            raise ValueError('Invalid path joint vector')
        count = max(1, int(np.ceil(np.max(np.abs(target-previous)/limits))))
        if count > 10000:
            raise ValueError('Path segment exceeds sampling budget')
        for i in range(1, count+1):
            current.update(zip(names, (previous+(target-previous)*i/count).tolist()))
            yield dict(current)
        previous = target
