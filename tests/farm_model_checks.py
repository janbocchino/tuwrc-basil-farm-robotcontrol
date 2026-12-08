"""Numerical checks of the expanded farm model in the arm-facing convention."""
import xml.etree.ElementTree as ET
import numpy as np
from tuwrc_stem_grasp_planner.scene import origin_matrix
from tuwrc_stem_grasp_planner.stations import station_table


def check_farm_model(urdf, layout, settings):
    root = ET.fromstring(urdf); farm = root.find("link[@name='farm']")
    base = origin_matrix(root.find("joint[@name='world_to_farm']/origin"))
    def visual(name):
        item = farm.find(f"visual[@name='{name}']")
        return (base @ origin_matrix(item.find('origin')))[:3, 3]
    black, white = visual('black_cap'), visual('white_cap')
    assert black[0] > white[0], 'Arm-view left must be black; right must be white'
    np.testing.assert_allclose(white[2]-black[2], .055, atol=1e-8)
    # In the arm view, left is world +X, and right is world -X.
    frame_right = base[0, 3]
    frame_left = frame_right+layout['extrusions']['length_parallel_to_rail_mm']*.001
    np.testing.assert_allclose(black[0]-frame_left, .150, atol=1e-8)
    assert .048 < frame_right-white[0] < .050
    axis = (white-black)/np.linalg.norm(white-black)
    up = np.array([0., 0, 1]); crown = up-axis*np.dot(up, axis); crown /= np.linalg.norm(crown)
    radius = layout['pipe']['nominal_outer_diameter_mm']*.0005
    stations = station_table(urdf, layout, settings)
    last_z = -np.inf
    for row in layout['holes']['holders']:
        name = f'plant_{row["id"]:02d}'
        expected = black+axis*row['x_from_black_cap_mm']*.001+crown*radius
        actual = visual(f'plant_hole_{row["id"]}')
        np.testing.assert_allclose(actual, expected, atol=1e-8)
        assert actual[2] > last_z, 'Hole heights must rise toward the arm-view right'
        last_z = actual[2]
        np.testing.assert_allclose(stations[name]['plant'], actual+crown*layout['cup']['rim_above_tube_mm']*.001, atol=1e-8)
