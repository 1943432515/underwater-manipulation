"""Measure local sphere clearance to the modeled jaw collision boxes."""
import argparse
from itertools import product
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from estimate_vehicle_trim import rotation, transform, vector


def jaw_boxes(urdf, angle):
    model = ET.parse(urdf).getroot()
    links = {link.get('name'): link for link in model.findall('link')}
    parents = {joint.find('child').get('link'): joint for joint in model.findall('joint')}
    root = 'bluerov2/alpha5_m1_link'

    def pose(link, articulated=None):
        if link == root:
            return np.eye(4)
        joint = parents[link]
        local = transform(joint.find('origin'))
        if articulated == link:
            local[:3, :3] = local[:3, :3] @ rotation(vector(joint.find('axis'), 'xyz'), angle)
        return pose(joint.find('parent').get('link')) @ local

    for suffix in ('rs1_130', 'rs1_139'):
        name = f'bluerov2/alpha5_{suffix}_link'
        joint_pose = pose(name, articulated=name)
        for collision in links[name].findall('collision'):
            shape = collision.find('geometry/box')
            if shape is None:
                raise ValueError(f'Expected a jaw box on {name}')
            inverse = np.linalg.inv(joint_pose @ transform(collision.find('origin')))
            yield f'{suffix}/{collision.get("name")}', inverse, vector(shape, 'size') / 2


def clearance(center, boxes):
    point = np.r_[center, 1.0]
    return min((float(np.linalg.norm(np.maximum(np.abs((inverse @ point)[:3]) - half, 0))) - .015, name)
               for name, inverse, half in boxes)


def measure(urdf, angle):
    boxes = list(jaw_boxes(urdf, angle))
    nominal = np.array([0, 0, .185])
    nominal_gap, nominal_link = clearance(nominal, boxes)
    offsets = [np.array(values) * .001 for values in product(range(-6, 7), repeat=3)
               if sum(v * v for v in values) <= 36]
    samples = [(clearance(nominal + offset, boxes), offset.tolist()) for offset in offsets]
    (minimum, nearest), where = min(samples)
    return {'angle_rad': angle, 'nominal_clearance_m': nominal_gap, 'nominal_nearest': nominal_link,
            'grid_minimum_clearance_m': minimum, 'grid_minimum_offset_m': where, 'grid_nearest': nearest,
            'grid_centers_in_collision': sum(distance < 0 for (distance, _), _ in samples), 'grid_centers': len(samples)}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    args = parser.parse_args()
    print(json.dumps({'configurations': [measure(args.urdf, value) for value in (.35, .42)],
                      'note': 'Sphere radius 15 mm, 1 mm grid within 6 mm of modeled contact center. '
                              'Jaw collision boxes only. Excludes MoveIt padding, other links and trajectories.'}, indent=2))
