"""Recalculate recorded camera points using the existing fixed-jaw tip candidate."""
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from robot_model import FIXED_JAW_TIP_IN_TOOL_M
from so101_kinematics import degrees_from_raw, forward_kinematics

ROOT = Path(__file__).resolve().parents[1]
samples_file = ROOT / 'ui/data/camera_head_samples.json'
calibration_file = ROOT / 'calibration/follower_new_FK_IK.json'
samples = json.loads(samples_file.read_text(encoding='utf-8'))
calibration = json.loads(calibration_file.read_text(encoding='utf-8'))
points = samples['points']
if len(points) != 5:
    raise SystemExit('Expected four fit points and one held-out point')
pixels = np.asarray([point['pixel'] for point in points], dtype=float)
tips = []
for point in points:
    angles = degrees_from_raw(point['raw_positions'], calibration)
    transform = forward_kinematics(angles)
    tips.append((transform @ np.array([*FIXED_JAW_TIP_IN_TOOL_M, 1.0]))[:3])
tips = np.asarray(tips)
matrix, _ = cv2.findHomography(pixels[:4], tips[:4, :2])
if matrix is None:
    raise SystemExit('Four fit points do not define a homography')
predicted = cv2.perspectiveTransform(pixels[4:].reshape(1, 1, 2), matrix).reshape(2)
report = {
    'source_samples_sha256': hashlib.sha256(samples_file.read_bytes()).hexdigest(),
    'calibration_sha256': hashlib.sha256(calibration_file.read_bytes()).hexdigest(),
    'tip_offset_in_gripper_frame_m': list(FIXED_JAW_TIP_IN_TOOL_M),
    'tip_physically_verified_for_this_robot': False,
    'points_tip_xyz_m': tips.tolist(),
    'held_out_error_mm': float(np.linalg.norm(predicted - tips[4, :2]) * 1000),
    'tip_z_spread_mm': float(np.ptp(tips[:, 2]) * 1000),
    'candidate_only_do_not_use_for_motion': True,
}
output = ROOT / 'ui/data/camera_head_fk_audit.json'
output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
print(json.dumps(report, indent=2))
