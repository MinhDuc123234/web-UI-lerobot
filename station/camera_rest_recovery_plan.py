"""Build a rest-pose recovery plan; reading the robot does not move it."""
import json
import math
from pathlib import Path

import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import ACTIVE_PROFILE, PORT, READ_CAL_DIR, READ_ROBOT_ID, load_active_calibration
from so101_kinematics import JOINTS
from wrist_roll_reference import saved_wrist_roll

root = Path(__file__).resolve().parents[1]
rest_path = READ_CAL_DIR / 'rest_pose.json' if ACTIVE_PROFILE else root / 'calibration/ui_follower_rest_pose.json'
rest = json.loads(rest_path.read_text(encoding='utf-8'))
if rest.get('robot_id') != READ_ROBOT_ID or (ACTIVE_PROFILE and rest.get('profile_name') != ACTIVE_PROFILE):
    raise ValueError('Rest pose không thuộc tay đang dùng')
calibration = load_active_calibration()
samples = json.loads((root / 'ui/data/camera_head_samples.json').read_text(encoding='utf-8'))
table_z = float(np.median([p['tcp_xyz_m'][2] for p in samples['points']]))
robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID,
    calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    if not robot.bus.is_calibrated:
        raise ValueError('Calibration servo không khớp')
    raw = {k: int(v) for k, v in robot.bus.sync_read('Present_Position', normalize=False).items()}
finally:
    robot.bus.disconnect(disable_torque=False)
start = np.array([raw[n] for n in JOINTS], dtype=float)
goal = np.array([rest['raw_positions'][n] for n in JOINTS], dtype=float)
saved_roll = saved_wrist_roll(calibration)
if saved_roll is not None:
    goal[JOINTS.index('wrist_roll')] = saved_roll
for i, name in enumerate(JOINTS):
    if not np.isfinite(goal[i]) or not calibration[name]['range_min'] <= goal[i] <= calibration[name]['range_max']:
        raise ValueError(f'Rest pose của {name} nằm ngoài dải calibration')
count = max(1, math.ceil(float(np.max(np.abs(goal - start))) / 35))
waypoints = []
for i in range(1, count + 1):
    values = start + (goal - start) * i / count
    waypoints.append({'phase': 'return', 'raw': {n: int(round(v)) for n, v in zip(JOINTS, values)}})
print(json.dumps({'start_raw': raw, 'waypoints': waypoints, 'table_z_model_m': table_z,
                  'rest_raw': {n: int(round(v)) for n, v in zip(JOINTS, goal)}}))
