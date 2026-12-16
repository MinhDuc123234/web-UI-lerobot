"""Extend only the follower elbow maximum to its observed manual position.

Writes motor configuration and the corresponding LeRobot calibration file.
Requires the joint monitor to release COM7 and elbow torque to be off.
"""
import hashlib
import json
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

ROOT = Path(__file__).resolve().parents[1]
CAL_DIR = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower'
CAL_FILE = CAL_DIR/'follower_com7.json'


def main():
    sample = json.loads((ROOT/'ui/data/elbow-range.json').read_text())
    if abs(time.time()*1000 - sample['timestamp_ms']) > 300000:
        raise SystemExit('Recorded elbow range is stale; aborting.')
    original = CAL_FILE.read_bytes()
    calibration = json.loads(original)
    joint = calibration['elbow_flex']
    old_max = joint['range_max']
    new_max = int(sample['observed_max'])
    if not old_max < new_max <= 4095 or new_max - old_max > 100:
        raise SystemExit('Observed maximum is not a small extension of the current range.')
    backup_dir = ROOT/'data/calibration_backups'
    backup_dir.mkdir(parents=True, exist_ok=True)
    backup = backup_dir/(f'follower_com7_before_elbow_{time.strftime("%Y%m%d_%H%M%S")}.json')
    backup.write_bytes(original)
    robot = SO101Follower(SO101FollowerConfig(port='COM7', id='follower_com7', calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    changed = False
    try:
        if not bus.is_calibrated:
            raise RuntimeError('File and motor calibration do not match; no changes made.')
        if int(bus.read('Torque_Enable', 'elbow_flex', normalize=False)) != 0:
            raise RuntimeError('Elbow torque must already be off; no changes made.')
        current_max = int(bus.read('Max_Position_Limit', 'elbow_flex', normalize=False))
        if current_max != old_max or CAL_FILE.read_bytes() != original:
            raise RuntimeError('Calibration changed during preparation; no changes made.')
        bus.write('Max_Position_Limit', 'elbow_flex', new_max, normalize=False, num_retry=1)
        changed = True
        if int(bus.read('Max_Position_Limit', 'elbow_flex', normalize=False)) != new_max:
            raise RuntimeError('Motor limit verification failed.')
        joint['range_max'] = new_max
        tmp = CAL_FILE.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(calibration, indent=4)+'\n')
        tmp.replace(CAL_FILE)
        print(json.dumps({'old_max': old_max, 'new_max': new_max, 'old_min': joint['range_min'],
                          'backup': str(backup), 'new_sha256': hashlib.sha256(CAL_FILE.read_bytes()).hexdigest()}))
    except BaseException:
        if changed and CAL_FILE.read_bytes() == original:
            bus.write('Max_Position_Limit', 'elbow_flex', old_max, normalize=False, num_retry=1)
        raise
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == '__main__':
    main()
