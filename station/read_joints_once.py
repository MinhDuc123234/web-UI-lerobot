"""Read follower positions once and release COM7 immediately."""
import json
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from so101_kinematics import degrees_from_raw, forward_kinematics
from robot_config import PORT, READ_CAL_DIR, READ_CAL_FILE, READ_ROBOT_ID

ROOT = Path(__file__).resolve().parents[1]
calibration = json.loads(READ_CAL_FILE.read_text())
robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID, calibration_dir=READ_CAL_DIR,
                                          disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    if not robot.bus.is_calibrated:
        raise RuntimeError('Motor calibration mismatch')
    raw = {k: int(v) for k, v in robot.bus.sync_read('Present_Position', normalize=False).items()}
    tool = forward_kinematics(degrees_from_raw(raw, calibration))
    data = {'timestamp_ms': time.time()*1000, 'joint_degrees': degrees_from_raw(raw, calibration),
            'raw_positions': raw, 'fk_tool_mm': [float(v*1000) for v in tool[:3, 3]]}
    (ROOT/'ui/data/joint-monitor.json').write_text(json.dumps(data))
    print(json.dumps(data, indent=2))
finally:
    robot.bus.disconnect(disable_torque=False)
