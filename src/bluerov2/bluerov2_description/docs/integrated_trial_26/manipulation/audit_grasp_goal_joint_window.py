"""Estimate contact-center displacement allowed by the MoveIt joint goal box."""
import argparse
from itertools import product
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from estimate_vehicle_trim import rotation, transform, vector


def center_transform(urdf):
    model = ET.parse(urdf).getroot()
    parents = {joint.find('child').get('link'): joint for joint in model.findall('joint')}
    link = 'bluerov2/alpha5_contact_center'
    chain = []
    while link != 'bluerov2/base_link':
        joint = parents[link]
        movable = joint.get('type') in ('revolute', 'continuous')
        chain.append((joint.get('name'), transform(joint.find('origin')),
                      vector(joint.find('axis'), 'xyz') if movable else None))
        link = joint.find('parent').get('link')

    def center(positions):
        pose = np.eye(4)
        for name, origin, axis in reversed(chain):
            pose = pose @ origin
            if axis is not None:
                pose[:3, :3] = pose[:3, :3] @ rotation(axis, positions[name])
        return pose[:3, 3]

    return center


def measure(urdf, trial):
    names = [f'bluerov2/alpha5_axis_{axis}' for axis in 'bcde']
    rows = (json.loads(line) for line in (trial / 'approach/trace.jsonl').open())
    last = None
    for row in rows:
        joints = row.get('arm_and_jaw_positions', {})
        if row['kind'] == 'target' and all(name in joints for name in names):
            last = row
    if last is None:
        raise ValueError('No joint feedback was retained')
    actual = {name: last['arm_and_jaw_positions'][name] for name in names}
    center = center_transform(urdf)
    origin = center(actual)
    windows = []
    for tolerance in (.010, .003):
        # Sample 81 points including all corners of the independent joint box.
        displacements = [float(np.linalg.norm(center({name: actual[name] + value for name, value in zip(names, shifts)}) - origin))
                         for shifts in product((-tolerance, 0., tolerance), repeat=len(names))]
        windows.append({'joint_tolerance_rad': tolerance, 'samples': len(displacements),
                        'max_sampled_center_displacement_m': max(displacements)})
    return {'joint_stamp_ns': last['joint_stamp_ns'], 'reference_joints_rad': actual,
            'reference_center_base_m': origin.tolist(), 'windows': windows,
            'note': 'Kinematic sensitivity around measured terminal joints. A box sample is not the actual commanded or executed goal error.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('trial', type=Path)
    args = parser.parse_args()
    print(json.dumps(measure(args.urdf, args.trial), indent=2))
