"""Read a single follower pose for manual camera calibration; never writes to motors."""
import json
import math
import sys
import time

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_CAL_FILE, READ_ROBOT_ID, load_active_calibration
from so101_kinematics import degrees_from_raw, forward_kinematics
from robot_model import FIXED_JAW_TIP_IN_TOOL_M
import numpy as np

robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID,
    calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    if not robot.bus.is_calibrated:
        raise RuntimeError('Calibration LeLab khong khop EEPROM')
    calibration = load_active_calibration()
    first = {k: int(v) for k, v in robot.bus.sync_read('Present_Position', normalize=False).items()}
    time.sleep(0.25)
    raw = {k: int(v) for k, v in robot.bus.sync_read('Present_Position', normalize=False).items()}
    if any(abs(raw[n] - first[n]) > 5 for n in raw):
        raise RuntimeError('Tay dang di chuyen; hay giu yen roi thu lai')
    angles = degrees_from_raw(raw, calibration)
    transform = forward_kinematics(angles)
    frame = transform[:3, 3].tolist()
    tcp = (transform @ np.array([*FIXED_JAW_TIP_IN_TOOL_M, 1.0]))[:3].tolist()
    if not all(math.isfinite(x) for x in tcp):
        raise ValueError('Invalid FK result')
    print(json.dumps({'raw_positions': raw, 'joint_degrees': angles, 'tcp_xyz_m': tcp,
        'gripper_frame_xyz_m': frame, 'tcp_reference': 'fixed_jaw_tip_candidate',
        'tcp_offset_in_gripper_frame_m': list(FIXED_JAW_TIP_IN_TOOL_M),
        'tcp_physically_verified_for_current_calibration': False}))
finally:
    robot.bus.disconnect(disable_torque=False)
