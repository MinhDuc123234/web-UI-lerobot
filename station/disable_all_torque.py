"""Disable torque on all six SO-ARM101 follower motors and verify it."""
import json
from pathlib import Path
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_ROBOT_ID

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID, calibration_dir=READ_CAL_DIR,
                                          disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    if not robot.bus.is_calibrated:
        raise RuntimeError('Motor calibration mismatch')
    before = {k: int(v) for k, v in robot.bus.sync_read('Torque_Enable', normalize=False).items()}
    robot.bus.disable_torque(list(JOINTS), num_retry=1)
    after = {k: int(v) for k, v in robot.bus.sync_read('Torque_Enable', normalize=False).items()}
    print(json.dumps({'torque_before': before, 'torque_after': after}, indent=2))
    if any(after[k] != 0 for k in JOINTS):
        raise RuntimeError('Torque-off verification failed')
finally:
    robot.bus.disconnect(disable_torque=False)
