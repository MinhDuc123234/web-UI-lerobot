"""Read-only status query for follower servo ID 3 / elbow_flex."""
import json
from pathlib import Path
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import PORT, READ_CAL_DIR, READ_ROBOT_ID

robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID, calibration_dir=READ_CAL_DIR,
                                          disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    bus = robot.bus
    if not bus.is_calibrated:
        raise RuntimeError('Calibration mismatch')
    fields = ('Torque_Enable', 'Present_Position', 'Goal_Position', 'Present_Voltage',
              'Present_Temperature', 'Present_Load', 'Moving', 'Hardware_Error_Status')
    result = {'servo_id': 3, 'joint': 'elbow_flex'}
    for field in fields:
        try:
            result[field] = int(bus.read(field, 'elbow_flex', normalize=False, num_retry=1))
        except Exception as exc:
            result[field] = f'unavailable: {type(exc).__name__}: {exc}'
    print(json.dumps(result, indent=2))
finally:
    robot.bus.disconnect(disable_torque=False)
