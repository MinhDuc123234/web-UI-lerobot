"""Compare a camera pixel with the current FK estimate; never commands motors."""
import json
import math
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
request = json.loads(sys.argv[1])
samples = json.loads((ROOT / 'ui/data/camera_head_samples.json').read_text(encoding='utf-8'))
if len(samples.get('points', [])) < 5 or not samples.get('candidate'):
    raise ValueError('Chưa có đủ 5 điểm calibration camera')
width, height = request['width'], request['height']
if (width, height) != (samples.get('width'), samples.get('height')):
    raise ValueError('Độ phân giải camera khác lúc calibration')
pixel = np.asarray(request['pixel'], dtype=float)
if (pixel.shape != (2,) or not np.isfinite(pixel).all() or
        not (0 <= pixel[0] < width and 0 <= pixel[1] < height)):
    raise ValueError('Điểm ảnh không hợp lệ')
matrix = np.asarray(samples['candidate']['pixel_to_robot_xy'], dtype=float)
point = matrix @ np.r_[pixel, 1.0]
if not np.isfinite(point).all() or abs(point[2]) < 1e-8:
    raise ValueError('Không thể đổi điểm ảnh sang tọa độ')
camera_xy = point[:2] / point[2]
if not np.isfinite(camera_xy).all():
    raise ValueError('Tọa độ camera không hợp lệ')
process = subprocess.run([sys.executable, '-X', 'utf8', str(ROOT / 'station/camera_calibration_read.py')],
                         capture_output=True, text=True, encoding='utf-8', timeout=15)
if process.returncode:
    raise RuntimeError(process.stderr.strip()[-600:] or 'Không đọc được servo')
pose = json.loads(process.stdout.strip().splitlines()[-1])
fk_xyz = np.asarray(pose['tcp_xyz_m'], dtype=float)
delta = (fk_xyz[:2] - camera_xy) * 1000
plane_z = float(np.median([p['tcp_xyz_m'][2] for p in samples['points']]))
polygon = cv2.convexHull(np.array([p['pixel'] for i,p in enumerate(samples['points']) if p.get('role', 'validation' if i == 4 else 'calibration') != 'validation'], dtype=np.float32))
outside = cv2.pointPolygonTest(polygon, tuple(float(v) for v in pixel), False) < 0
result = {
    'pixel': pixel.tolist(),
    'camera_xy_mm': (camera_xy * 1000).tolist(),
    'fk_tcp_xyz_mm': (fk_xyz * 1000).tolist(),
    'delta_xy_mm': delta.tolist(),
    'difference_mm': float(np.linalg.norm(delta)),
    'fk_z_relative_to_plane_mm': float((fk_xyz[2] - plane_z) * 1000),
    'joint_degrees': pose['joint_degrees'],
    'raw_positions': pose['raw_positions'],
    'outside_calibration': bool(outside),
    'tip_physically_verified': False,
}
if not all(math.isfinite(v) for v in [*result['camera_xy_mm'], *result['fk_tcp_xyz_mm'],
                                       *result['delta_xy_mm'], result['difference_mm'],
                                       result['fk_z_relative_to_plane_mm']]):
    raise ValueError('Kết quả FK không hợp lệ')
print(json.dumps(result))
