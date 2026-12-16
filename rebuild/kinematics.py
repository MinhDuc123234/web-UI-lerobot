"""SO-101 URDF FK and bounded, position-only IK; pure math, no motor writes."""
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'station'))
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics


def tool_pose(raw, calibration, tip_offset_m=None, joint_offsets_deg=None):
    angles = degrees_from_raw(raw, calibration)
    for name, value in (joint_offsets_deg or {}).items():
        if name not in JOINTS or not np.isfinite(value):
            raise ValueError('Invalid joint zero offset')
        angles[name] += value
    T = forward_kinematics(angles)
    if tip_offset_m is not None:
        point = np.asarray(tip_offset_m, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all():
            raise ValueError('Tool offset must contain three finite values')
        T = T.copy()
        T[:3, 3] += T[:3, :3] @ point
    return T


def position_ik(raw, calibration, target_m, *, tip_offset_m=None, joint_offsets_deg=None):
    """Return a bounded position solution. Does not test collision or execute."""
    target = np.asarray(target_m, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('Target must contain three finite coordinates')
    lo = np.asarray([calibration[j]['range_min'] for j in JOINTS], float)
    hi = np.asarray([calibration[j]['range_max'] for j in JOINTS], float)
    seed = np.asarray([raw[j] for j in JOINTS], float)
    if np.any(lo >= hi) or np.any(seed < lo) or np.any(seed > hi):
        raise ValueError('Starting pose outside calibrated joint limits')

    def pose(values):
        position = dict(raw, **dict(zip(JOINTS, values)))
        return tool_pose(position, calibration, tip_offset_m, joint_offsets_deg)

    def error(values):
        # Position error in mm, with a small bias toward the starting pose.
        return np.r_[(pose(values)[:3, 3]-target)*1000, (values-seed)*.002]

    result = least_squares(error, np.clip(seed, lo+.001, hi-.001), bounds=(lo, hi), max_nfev=300)
    goal = dict(raw, **{name: int(round(value)) for name, value in zip(JOINTS, result.x)})
    predicted = tool_pose(goal, calibration, tip_offset_m, joint_offsets_deg)
    difference = float(np.linalg.norm(predicted[:3, 3]-target)*1000)
    return {'ok': bool(result.success and difference < 1.), 'position_error_mm': difference,
            'target_m': target.tolist(), 'predicted_m': predicted[:3, 3].tolist(),
            'raw_positions': goal, 'orientation_constrained': False, 'collision_checked': False}
