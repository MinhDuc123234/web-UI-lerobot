"""Audit a provisional image-to-FK mapping; never commands robot motion."""
import json
from pathlib import Path
import numpy as np
from so101_kinematics import forward_kinematics

ROOT = Path(__file__).resolve().parents[1]


def main():
    spec = json.loads((ROOT / 'config/head_calibration_samples.json').read_text())
    pixels, positions = [], []
    for entry in spec['samples']:
        sample = json.loads((ROOT / 'data/fk_check' / (entry['id'] + '.json')).read_text())
        angles = sample['joint-monitor']['joint_degrees']
        pixels.append(entry['pixel'])
        positions.append(forward_kinematics(angles)[:2, 3] * 1000)
    X = np.column_stack((np.asarray(pixels, float), np.ones(len(pixels))))
    Y = np.asarray(positions)
    if len(X) < 5 or np.linalg.matrix_rank(X) < 3:
        raise SystemExit('At least five non-collinear samples are required')
    errors = []
    for i in range(len(X)):
        mask = np.arange(len(X)) != i
        weights = np.linalg.lstsq(X[mask], Y[mask], rcond=None)[0]
        errors.append(float(np.linalg.norm(X[i] @ weights - Y[i])))
    matrix = np.linalg.lstsq(X, Y, rcond=None)[0]
    report = {'sample_count': len(X), 'method': 'affine preview; leave-one-out validation',
              'median_error_mm': float(np.median(errors)), 'max_error_mm': float(max(errors)),
              'errors_mm': errors, 'image_to_fk_xy': matrix.tolist(),
              'image_size': spec['image_size'], 'valid_for_robot_motion': False,
              'reason': 'Manual pixel estimates and URDF tool origin; attached fingertips and camera mapping are unverified.'}
    path = ROOT / 'ui/data/calibration-preview.json'
    path.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
