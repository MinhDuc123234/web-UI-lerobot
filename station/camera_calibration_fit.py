"""Fit calibration correspondences and report independent validation error."""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

path = Path(sys.argv[1])
data = json.loads(path.read_text(encoding='utf-8'))
points = data['points']
if len(points) < 5:
    raise ValueError('Need at least four calibration points and one validation point')
pixels = np.array([p['pixel'] for p in points], dtype=np.float64)
xyz = np.array([p['tcp_xyz_m'] for p in points], dtype=np.float64)
if not np.isfinite(pixels).all() or not np.isfinite(xyz).all():
    raise ValueError('Non-finite point')
cal_indices = [i for i, p in enumerate(points) if p.get('role', 'validation' if i == 4 else 'calibration') != 'validation']
val_indices = [i for i, p in enumerate(points) if p.get('role', 'validation' if i == 4 else 'calibration') == 'validation']
if len(cal_indices) < 4 or not val_indices:
    raise ValueError('Need four calibration points and one independent validation point')
if cv2.contourArea(cv2.convexHull(pixels[cal_indices].astype(np.float32))) < 500:
    raise ValueError('Calibration pixels must be spread out')
matrix, _ = cv2.findHomography(pixels[cal_indices], xyz[cal_indices, :2], method=0)
if matrix is None or not np.isfinite(matrix).all():
    raise ValueError('Cannot fit homography; choose four spread-out points')
predicted = cv2.perspectiveTransform(pixels[val_indices].reshape(1, -1, 2), matrix).reshape(-1, 2)
error = float(np.max(np.linalg.norm(predicted - xyz[val_indices, :2], axis=1)) * 1000)
result = {'pixel_to_robot_xy': matrix.tolist(), 'validation_error_mm': error,
          'tcp_z_spread_mm': float(np.ptp(xyz[:, 2]) * 1000),
          'warning': 'Candidate only: FK, TCP, table contact and camera calibration require independent verification.'}
print(json.dumps(result))
