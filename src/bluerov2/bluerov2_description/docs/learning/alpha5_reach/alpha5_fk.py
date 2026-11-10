"""Forward kinematics for the integrated Alpha 5 chain from its rendered URDF."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


BASE = 'bluerov2/base_link'
TIP = 'bluerov2/alpha5_contact_center'


def vector(element, key, default):
    return np.fromstring(element.attrib.get(key, default), sep=' ', dtype=float)


class Alpha5Chain:
    def __init__(self, urdf: Path):
        robot = ET.parse(urdf).getroot()
        parents = {joint.find('child').attrib['link']: joint for joint in robot.findall('joint')}
        cursor = TIP
        links = []
        while cursor != BASE:
            joint = parents[cursor]
            links.append(joint)
            cursor = joint.find('parent').attrib['link']
        self.joints = []
        self.names = []
        self.limits = []
        for joint in reversed(links):
            kind = joint.attrib['type']
            if kind not in ('fixed', 'revolute', 'continuous'):
                raise ValueError(f'Unsupported joint type {kind}')
            origin = joint.find('origin')
            xyz = vector(origin, 'xyz', '0 0 0') if origin is not None else np.zeros(3)
            rpy = vector(origin, 'rpy', '0 0 0') if origin is not None else np.zeros(3)
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
            transform[:3, 3] = xyz
            axis_element = joint.find('axis')
            axis = vector(axis_element, 'xyz', '1 0 0') if axis_element is not None else None
            if axis is not None:
                axis /= np.linalg.norm(axis)
            self.joints.append((joint.attrib['name'], kind, transform, axis))
            if kind != 'fixed':
                name = joint.attrib['name']
                self.names.append(name)
                limit = joint.find('limit')
                self.limits.append((float(limit.attrib['lower']), float(limit.attrib['upper'])))
        self.limits = np.array(self.limits)

    def transform(self, angles):
        angles = np.asarray(angles, dtype=float)
        if angles.shape != (len(self.names),):
            raise ValueError(f'Expected {len(self.names)} joint angles, got {angles.shape}')
        pose = np.eye(4)
        index = 0
        for _, kind, origin, axis in self.joints:
            pose = pose @ origin
            if kind != 'fixed':
                motion = np.eye(4)
                motion[:3, :3] = Rotation.from_rotvec(axis * angles[index]).as_matrix()
                pose = pose @ motion
                index += 1
        return pose

    def position(self, angles):
        return self.transform(angles)[:3, 3]

    def angles_from_feedback(self, joints):
        return np.array([joints[name] for name in self.names], dtype=float)
