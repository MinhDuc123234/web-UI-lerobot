"""Read-only preview: head-camera pen detection -> experimental position -> IK.

Does not command motors. The experimental camera fit maps a manually selected
point to the URDF tool origin, and is not valid for physical movement.
"""
import json
import time
from pathlib import Path

import cv2
import numpy as np

from ik_preview import solve_preview
from so101_kinematics import degrees_from_raw, forward_kinematics

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'ui/data'


def read_fresh(path, timeout_s=3):
    value = json.loads(path.read_text())
    age = time.time() * 1000 - value['timestamp_ms']
    if abs(age) > timeout_s * 1000:
        raise ValueError(f'{path.name} is stale')
    return value


def compute():
    vision = read_fresh(DATA / 'vision-state.json')
    joints = read_fresh(DATA / 'joint-monitor.json')
    calibration = json.loads((DATA / 'calibration-preview.json').read_text())
    samples = json.loads((ROOT / 'config/head_calibration_samples.json').read_text())
    result = {'timestamp_ms': time.time() * 1000, 'status': 'blocked',
              'motion_allowed': False, 'position_verified': False,
              'reason': 'Camera mapping and attached fingertips are not verified.'}
    candidates = [obj for obj in vision.get('objects', []) if obj.get('source') == 'colour' and obj.get('center_px')]
    if not candidates:
        result['reason'] = 'No blue pen candidate in head camera.'
        return result
    pixel = np.asarray(candidates[0]['center_px'], float)
    if pixel.shape != (2,) or not np.isfinite(pixel).all():
        raise ValueError('Invalid detected pixel')
    hull = cv2.convexHull(np.asarray([s['pixel'] for s in samples['samples']], dtype=np.float32))
    inside = cv2.pointPolygonTest(hull, tuple(map(float, pixel)), False) >= 0
    weights = np.asarray(calibration['image_to_fk_xy'], float)
    xy = np.r_[pixel, 1.] @ weights
    result.update(pen_pixel=pixel.tolist(), in_sample_area=bool(inside),
                  estimated_model_xy_mm=xy.tolist(),
                  camera_fit_max_error_mm=calibration['max_error_mm'])
    if not inside:
        result['reason'] = 'Pen is outside the sampled area; camera mapping would extrapolate.'
        return result
    calibration_path = ROOT/'calibration/ui_follower.json'
    motor_cal = json.loads(calibration_path.read_text())
    raw = joints['raw_positions']
    current = forward_kinematics(degrees_from_raw(raw, motor_cal))[:3, 3] * 1000
    # Preserve the current tool-origin height only to preview math; this is not
    # the pen height, a grasp pose, or a collision-checked path.
    ik = solve_preview(raw, motor_cal, [xy[0], xy[1], current[2]])
    result.update(ik_preview=ik, assumed_tool_z_mm=float(current[2]),
                  reason='Experimental camera mapping and tool tip are unverified; IK is position-only and not collision checked.')
    return result


def main():
    print('Read-only grasp preview started.', flush=True)
    while True:
        try:
            data = compute()
        except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
            data = {'timestamp_ms': time.time() * 1000, 'status': 'blocked',
                    'motion_allowed': False, 'reason': str(exc)}
        temp = DATA / 'grasp-preview.tmp'
        temp.write_text(json.dumps(data))
        try:
            temp.replace(DATA / 'grasp-preview.json')
        except PermissionError:
            pass
        time.sleep(.7)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
