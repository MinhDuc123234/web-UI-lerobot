"""Compute a read-only SO-101 IK preview from the live COM7 joint stream.

Example: python station/ik_preview.py --delta 5 0 0
Targets use the URDF base frame and tool origin, not the attached fingertip.
No motor commands are sent. This preview is not a collision-checked motion plan.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics

ROOT = Path(__file__).resolve().parents[1]
UI_CALIBRATION = ROOT/'calibration/ui_follower.json'


def solve_preview(raw, calibration, target_mm):
    """Solve a bounded position-only IK problem, preferring the starting configuration."""
    target = np.asarray(target_mm, dtype=float)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError('Target must contain three finite coordinates in mm')
    raw = {key: float(value) for key, value in raw.items()}
    lo = np.array([calibration[name]['range_min'] for name in JOINTS], float)
    hi = np.array([calibration[name]['range_max'] for name in JOINTS], float)
    seed = np.array([raw[name] for name in JOINTS], float)
    if np.any(seed < lo) or np.any(seed > hi) or np.any(lo >= hi):
        raise ValueError('Current joint position is outside calibrated limits')

    def position(values):
        current = dict(raw, **dict(zip(JOINTS, values)))
        return forward_kinematics(degrees_from_raw(current, calibration))[:3, 3] * 1000

    def residual(values):
        # A small regularizer chooses a nearby configuration for a position-only task.
        return np.r_[position(values) - target, (values - seed) * .002]

    result = least_squares(residual, np.clip(seed, lo + .001, hi - .001), bounds=(lo, hi), max_nfev=300)
    goal = dict(raw, **{key: int(round(value)) for key, value in zip(JOINTS, result.x)})
    actual = forward_kinematics(degrees_from_raw(goal, calibration))[:3, 3] * 1000
    error = float(np.linalg.norm(actual - target))
    return {'ok': bool(result.success and error < 1.0), 'target_mm': target.tolist(),
            'predicted_mm': actual.tolist(), 'position_error_mm': error,
            'joint_degrees': degrees_from_raw(goal, calibration),
            'joint_delta_deg': {name: (goal[name] - raw[name]) * 360 / 4095 for name in JOINTS},
            'motion_authorized': False, 'collision_checked': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--delta', nargs=3, type=float, default=[0., 0., 0.], metavar=('X', 'Y', 'Z'), help='Target displacement in base-frame mm')
    parser.add_argument('--calibration', type=Path, default=UI_CALIBRATION)
    args = parser.parse_args()
    state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
    if abs(time.time()*1000 - state['timestamp_ms']) > 3000:
        raise SystemExit('Joint monitor is offline or stale')
    calibration = json.loads(args.calibration.read_text())
    raw = state['raw_positions']
    current = forward_kinematics(degrees_from_raw(raw, calibration))[:3, 3] * 1000
    result = solve_preview(raw, calibration, current + np.asarray(args.delta))
    result['current_mm'] = current.tolist()
    result['note'] = 'URDF tool origin only; camera, attached fingertips and physical FK not verified.'
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
