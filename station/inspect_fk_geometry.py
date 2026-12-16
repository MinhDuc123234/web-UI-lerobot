"""Inspect the URDF elbow geometry, without accessing hardware."""
import numpy as np
from so101_kinematics import forward_kinematics

angles = dict(shoulder_pan=0, shoulder_lift=0, elbow_flex=0, wrist_flex=0, wrist_roll=0, gripper=0)
for elbow in (-90, -80, -45, 0, 45, 80, 90):
    angles['elbow_flex'] = elbow
    shoulder, joint, wrist = [forward_kinematics(angles, link)[:3, 3] for link in
                               ('upper_arm_link', 'lower_arm_link', 'wrist_link')]
    upper, lower = joint - shoulder, wrist - joint
    cosine = np.dot(upper, lower) / (np.linalg.norm(upper) * np.linalg.norm(lower))
    print(f'elbow={elbow:+4d} deg  segment alignment={cosine:.3f}')
