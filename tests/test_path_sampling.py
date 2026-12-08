import sys
from pathlib import Path
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/robot_control/tuwrc_stem_grasp_planner'))
from tuwrc_stem_grasp_planner.path_sampling import joint_samples


def test_collision_sampling_includes_middle_of_sparse_motion():
    points = list(joint_samples({'rail_joint': 0., '2': 0., '6': .017},
                               ['rail_joint', '2'], [[.02, .2]]))
    assert any(.009 < p['rail_joint'] < .011 and .09 < p['2'] < .11 for p in points)
    assert all(p['6'] == .017 for p in points)
    delta = np.diff([[p['rail_joint'], p['2']] for p in points], axis=0)
    assert np.max(abs(delta[:, 0])) <= .001+1e-12
    assert np.max(abs(delta[:, 1])) <= .01+1e-12
    assert points[-1]['rail_joint'] == .02 and points[-1]['2'] == .2


@pytest.mark.parametrize('names,points', [(['2','2'], [[0, 0]]), (['unknown'], [[0]]),
                                        (['2'], [[float('nan')]]), (['2'], [[0, 1]])])
def test_invalid_path_never_yields_executable_samples(names, points):
    with pytest.raises(ValueError):
        list(joint_samples({'2': 0.}, names, points))
