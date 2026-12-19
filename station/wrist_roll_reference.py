"""Read the user-recorded wrist-roll pose for the active robot profile."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from robot_config import ACTIVE_PROFILE, READ_CAL_DIR, READ_ROBOT_ID
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics


def reference_path():
    root = Path(__file__).resolve().parents[1]
    return READ_CAL_DIR / 'camera_up_wrist_roll.json' if ACTIVE_PROFILE else root / 'calibration/camera_up_wrist_roll.json'


def calibration_hash(calibration):
    return hashlib.sha256(json.dumps(calibration, sort_keys=True, separators=(',', ':')).encode('utf-8')).hexdigest()


def saved_reference(calibration):
    path = reference_path()
    if not path.exists():
        return None
    data = json.loads(path.read_text(encoding='utf-8'))
    if (data.get('robot_id') != READ_ROBOT_ID or data.get('profile_name') != ACTIVE_PROFILE or
            data.get('calibration_sha256') != calibration_hash(calibration)):
        raise ValueError('Góc wrist_roll đã lưu không khớp tay hoặc calibration hiện tại; cần ghi lại')
    raw = data.get('wrist_roll_raw')
    if (isinstance(raw, bool) or not isinstance(raw, int) or
            not calibration['wrist_roll']['range_min'] <= raw <= calibration['wrist_roll']['range_max']):
        raise ValueError('Góc wrist_roll đã lưu ngoài dải calibration')
    return data


def saved_wrist_roll(calibration):
    data = saved_reference(calibration)
    return None if data is None else data['wrist_roll_raw']


def camera_up_in_tool(calibration, data):
    """Infer the tool-fixed direction the user has positioned facing world-up."""
    pose = data.get('reference_raw_positions')
    if not isinstance(pose, dict) or any(not isinstance(pose.get(n), (int, float)) for n in JOINTS):
        raise ValueError('Chưa lưu đủ tư thế camera hướng lên; cần ghi lại tư thế')
    rotation = forward_kinematics(degrees_from_raw(pose, calibration))[:3, :3]
    return rotation.T @ np.array([0., 0., 1.])


def camera_up_roll(values, calibration, up_in_tool):
    """Choose the available wrist angle that most closely points the reference upward."""
    q = np.asarray(values, dtype=float).copy()
    index = JOINTS.index('wrist_roll')
    preferred = float(q[index])
    low, high = calibration['wrist_roll']['range_min'], calibration['wrist_roll']['range_max']

    def score(raw):
        q[index] = raw
        rotation = forward_kinematics(degrees_from_raw(dict(zip(JOINTS, q)), calibration))[:3, :3]
        return float((rotation @ up_in_tool)[2])

    f0, f90, f180 = score(preferred), score(preferred + 4095 / 4), score(preferred + 4095 / 2)
    c = (f0 + f180) / 2
    a, b = (f0 - f180) / 2, f90 - c
    if math.hypot(a, b) < 1e-9:
        return float(np.clip(preferred, low, high))
    peak = preferred + math.atan2(b, a) * 4095 / (2 * math.pi)
    candidates = [float(low), float(high)]
    for k in range(-2, 3):
        value = peak + 4095 * k
        if low <= value <= high:
            candidates.append(value)
    ranked = [(score(value), value) for value in candidates]
    best = max(value for value, _ in ranked)
    return min((value for value_score, value in ranked if best - value_score < 1e-9), key=lambda x: abs(x - preferred))
