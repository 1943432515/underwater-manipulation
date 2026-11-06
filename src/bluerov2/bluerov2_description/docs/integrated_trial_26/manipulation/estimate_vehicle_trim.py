"""Estimate a test ballast offset from the expanded simulation URDF."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def vector(element, field, default='0 0 0'):
    return np.fromstring(element.get(field, default) if element is not None else default, sep=' ')


def rotation(axis, angle):
    x, y, z = axis / np.linalg.norm(axis)
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def transform(element):
    xyz = vector(element, 'xyz')
    roll, pitch, yaw = vector(element, 'rpy')
    rot = rotation(np.array([0, 0, 1]), yaw) @ rotation(np.array([0, 1, 0]), pitch) @ rotation(np.array([1, 0, 0]), roll)
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rot, xyz
    return matrix


def volume(geometry):
    shape, = geometry
    if shape.tag == 'box':
        return float(np.prod(vector(shape, 'size')))
    if shape.tag == 'cylinder':
        return math.pi * float(shape.get('radius')) ** 2 * float(shape.get('length'))
    if shape.tag == 'sphere':
        return (4 / 3) * math.pi * float(shape.get('radius')) ** 3
    raise ValueError(f'Unsupported collision geometry {shape.tag}')


def estimate(urdf, positions):
    model = ET.parse(urdf).getroot()
    links = {link.get('name'): link for link in model.findall('link')}
    parents = {joint.find('child').get('link'): joint for joint in model.findall('joint')}
    base = 'bluerov2/base_link'
    poses = {base: np.eye(4)}

    def pose(link):
        if link not in poses:
            joint = parents[link]
            motion = np.eye(4)
            value = positions.get(joint.get('name'), 0.0)
            if joint.get('type') in ('revolute', 'continuous'):
                motion[:3, :3] = rotation(vector(joint.find('axis'), 'xyz', '1 0 0'), value)
            elif joint.get('type') == 'prismatic':
                motion[:3, 3] = vector(joint.find('axis'), 'xyz', '1 0 0') * value
            poses[link] = pose(joint.find('parent').get('link')) @ transform(joint.find('origin')) @ motion
        return poses[link]

    mass_sum = displaced_mass_sum = 0.0
    gravity_moment = np.zeros(3)
    buoyancy_moment = np.zeros(3)
    for name, link in links.items():
        inertial = link.find('inertial')
        if inertial is not None:
            mass = float(inertial.find('mass').get('value'))
            mass_sum += mass
            gravity_moment += mass * (pose(name) @ transform(inertial.find('origin')))[:3, 3]
        for collision in link.findall('collision'):
            displaced_mass = 1000.0 * volume(collision.find('geometry'))
            displaced_mass_sum += displaced_mass
            buoyancy_moment += displaced_mass * (pose(name) @ transform(collision.find('origin')))[:3, 3]
    net = gravity_moment - buoyancy_moment
    hull_mass = float(links[base].find('inertial/mass').get('value'))
    return {'joint_positions_rad': positions, 'total_mass_kg': mass_sum, 'displaced_water_kg': displaced_mass_sum,
            'gravity_center_m': (gravity_moment / mass_sum).tolist(),
            'buoyancy_center_m': (buoyancy_moment / displaced_mass_sum).tolist(), 'gravity_minus_buoyancy_kg_m': net.tolist(),
            'predicted_pitch_deg': math.degrees(math.atan(-net[0] / net[2])),
            'candidate_hull_cog_x_delta_m': -net[0] / hull_mass,
            'note': 'Fully submerged primitive collisions, no overlapping-volume correction or thruster moment. Static estimate only.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('--arm', type=float, nargs=4, default=[0.0, 3.0, -1.57, .01])
    args = parser.parse_args()
    positions = {f'bluerov2/alpha5_axis_{axis}': value for axis, value in zip('bcde', args.arm)}
    print(json.dumps(estimate(args.urdf, positions), indent=2))
