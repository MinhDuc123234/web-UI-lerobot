"""Enable all six follower motors at their measured positions without moving."""
import json
import time
from pathlib import Path
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import CAL_DIR, PORT, ROBOT_ID

NAMES = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
ROOT = Path(__file__).resolve().parents[1]
state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
if abs(time.time()*1000-state['timestamp_ms']) > 30000:
    raise RuntimeError('Joint monitor is stale')
robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID, calibration_dir=CAL_DIR,
                                          disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    bus = robot.bus
    if not bus.is_calibrated:
        raise RuntimeError('Motor calibration mismatch')
    current = {k: int(v) for k, v in bus.sync_read('Present_Position', normalize=False).items()}
    if max(abs(current[k]-int(state['raw_positions'][k])) for k in NAMES) > 15:
        raise RuntimeError('Robot moved since the latest monitor sample')
    bus.sync_write('Goal_Position', current, normalize=False)
    bus.enable_torque(list(NAMES), num_retry=1)
    bus.sync_write('Goal_Position', current, normalize=False)
    torque = {k: int(v) for k, v in bus.sync_read('Torque_Enable', normalize=False).items()}
    print(json.dumps({'held_raw_positions': current, 'torque_enable': torque}, indent=2))
    if any(torque[k] != 1 for k in NAMES):
        raise RuntimeError('Torque-on verification failed')
finally:
    bus.disconnect(disable_torque=False)
