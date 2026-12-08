"""Build collision primitives directly from expanded current farm URDF visuals."""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


def origin_matrix(element):
    result = np.eye(4)
    if element is not None:
        result[:3, 3] = [float(v) for v in element.get('xyz', '0 0 0').split()]
        result[:3, :3] = Rotation.from_euler('xyz', [float(v) for v in element.get('rpy', '0 0 0').split()]).as_matrix()
    return result


def farm_primitives(urdf):
    root = ET.fromstring(urdf)
    joint = root.find("joint[@name='world_to_farm']")
    farm = root.find("link[@name='farm']")
    if farm is None or joint is None or joint.find('parent').get('link') != 'world':
        raise ValueError('Current URDF lacks the world-mounted farm scene')
    base = origin_matrix(joint.find('origin'))
    primitives = []
    for visual in farm.findall('visual'):
        geometry = visual.find('geometry')
        if geometry is None:
            continue
        shape = geometry.find('box')
        if shape is not None:
            kind, dimensions = 'box', [float(v) for v in shape.get('size').split()]
        else:
            shape = geometry.find('cylinder')
            if shape is None:
                continue
            # Hole markers are visuals, not solid obstacles.
            if float(shape.get('length')) < .01:
                continue
            kind, dimensions = 'cylinder', [float(shape.get('length')), float(shape.get('radius'))]
        primitives.append((kind, dimensions, base @ origin_matrix(visual.find('origin'))))
    return primitives
