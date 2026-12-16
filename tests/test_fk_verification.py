"""Independent URDF composition and installed LeRobot normalizer checks."""
import json
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'station'))
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics


def independent_fk(angles):
    root = ET.parse(ROOT/'models/so101/so101_new_calib.urdf').getroot()
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    chain, child = [], 'gripper_frame_link'
    while child != 'base_link':
        joint = joints[child]
        chain.append(joint)
        child = joint.find('parent').get('link')
    T = np.eye(4)
    for j in reversed(chain):
        origin = j.find('origin')
        xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
        rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
        fixed = np.eye(4)
        fixed[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        fixed[:3, 3] = xyz
        T = T @ fixed
        if j.get('type') == 'revolute':
            axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
            rot = np.eye(4)
            rot[:3, :3] = Rotation.from_rotvec(axis / np.linalg.norm(axis) * np.deg2rad(angles[j.get('name')])).as_matrix()
            T = T @ rot
    return T


class VerificationTests(unittest.TestCase):
    def test_fk_matches_independent_urdf_composition(self):
        rng = np.random.default_rng(103)
        for _ in range(30):
            angles = dict(zip(JOINTS, rng.uniform(-90, 90, len(JOINTS))))
            np.testing.assert_allclose(forward_kinematics(angles), independent_fk(angles), atol=1e-10)

    def test_raw_degrees_match_installed_lerobot(self):
        calibration = json.loads((ROOT/'calibration/follower.json').read_text())
        robot = SO101Follower(SO101FollowerConfig(port='UNUSED', id='follower',
                                                   calibration_dir=ROOT/'calibration', use_degrees=True))
        for fraction in (.1, .5, .9):
            raw = {name: round(calibration[name]['range_min']*(1-fraction)+calibration[name]['range_max']*fraction)
                   for name in JOINTS}
            expected = robot.bus._normalize({calibration[name]['id']:raw[name] for name in JOINTS})
            measured = degrees_from_raw(raw, calibration)
            for name in JOINTS:
                self.assertAlmostEqual(expected[calibration[name]['id']], measured[name])


if __name__ == '__main__':
    unittest.main()
