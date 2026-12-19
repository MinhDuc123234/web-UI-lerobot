"""Record the current pose for the active UI profile without commanding motion."""
import json
import os
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import ACTIVE_PROFILE, PORT, READ_CAL_DIR, READ_ROBOT_ID, load_active_calibration
from so101_kinematics import JOINTS

if not ACTIVE_PROFILE:
    raise RuntimeError('Hãy lưu calibration có tên cho tay này trước')
calibration = load_active_calibration()
robot = SO101Follower(SO101FollowerConfig(port=PORT, id=READ_ROBOT_ID,
    calibration_dir=READ_CAL_DIR, disable_torque_on_disconnect=False))
robot.bus.connect()
try:
    if not robot.bus.is_calibrated:
        raise RuntimeError('Calibration của servo đã thay đổi; hãy đo lại')
    first = {k: int(v) for k, v in robot.bus.sync_read('Present_Position', normalize=False).items()}
    time.sleep(.25)
    raw = {k: int(v) for k, v in robot.bus.sync_read('Present_Position', normalize=False).items()}
    if any(abs(raw[n] - first[n]) > 5 for n in (*JOINTS, 'gripper')):
        raise RuntimeError('Tay đang di chuyển; giữ yên ở rest pose rồi thử lại')
    if any(not calibration[n]['range_min'] <= raw[n] <= calibration[n]['range_max'] for n in (*JOINTS, 'gripper')):
        raise RuntimeError('Có khớp nằm ngoài dải calibration đã lưu')
    dest = Path(READ_CAL_DIR) / 'rest_pose.json'
    tmp = dest.with_suffix('.json.tmp')
    tmp.write_text(json.dumps({'robot_id': READ_ROBOT_ID, 'profile_name': ACTIVE_PROFILE,
                               'raw_positions': raw}, indent=2), encoding='utf-8')
    os.replace(tmp, dest)
    print(json.dumps({'path': str(dest), 'profile_name': ACTIVE_PROFILE}))
finally:
    robot.bus.disconnect(disable_torque=False)
