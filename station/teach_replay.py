"""Replay taught grasp and lift from the manually positioned approach pose.

No motion unless explicitly run with --run. Stop with the UI STOP button or
Ctrl+C. This only checks motor limits and following error, not table clearance,
grasp force or object location. Run without joint_monitor.py owning COM7.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'ui/data'
CAL_DIR = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower'
NAMES = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
COUNTS_PER_DEG = 4095/360
START_TOLERANCE_DEG = 3
STEP_DEG = .2
FOLLOW_LIMIT = 110


def command_id():
    try:
        data = json.loads((DATA/'command.json').read_text())
        return data.get('id'), data.get('cmd')
    except (OSError, ValueError):
        return None, None


def load_poses(calibration_bytes):
    cal = json.loads(calibration_bytes)
    poses = [json.loads((ROOT/'data/taught_poses'/f'{name}.json').read_text()) for name in ('approach', 'grasp', 'lift')]
    original_ids = {pose['calibration_sha256'] for pose in poses}
    current_id = hashlib.sha256(calibration_bytes).hexdigest()
    if original_ids != {current_id}:
        backups = (ROOT/'data/calibration_backups').glob('*.json')
        match = next((p for p in backups if hashlib.sha256(p.read_bytes()).hexdigest() in original_ids), None)
        if len(original_ids) != 1 or match is None:
            raise ValueError('Recorded calibration differs from the current calibration')
        previous = json.loads(match.read_text())
        old_max = previous['elbow_flex']['range_max']
        previous['elbow_flex']['range_max'] = cal['elbow_flex']['range_max']
        if previous != cal or cal['elbow_flex']['range_max'] < old_max:
            raise ValueError('Calibration changed beyond the verified elbow limit extension')
    for pose in poses:
        raw = pose['raw_positions']
        if set(raw) != set(NAMES) or any(not cal[k]['range_min'] <= raw[k] <= cal[k]['range_max'] for k in NAMES):
            raise ValueError(f"Pose {pose['name']} is outside calibration limits")
    return poses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true', help='Enable motor writes and replay grasp then lift')
    args = parser.parse_args()
    cal_bytes = (CAL_DIR/'follower_com7.json').read_bytes()
    poses = load_poses(cal_bytes)
    if not args.run:
        print('Poses and calibration checked. No motor commands sent. The start pose, object and path still need verification.')
        return
    robot = SO101Follower(SO101FollowerConfig(port='COM7', id='follower_com7', calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    enabled = False
    try:
        if not bus.is_calibrated or (CAL_DIR/'follower_com7.json').read_bytes() != cal_bytes:
            raise RuntimeError('Calibration mismatch')
        mode = bus.sync_read('Operating_Mode', normalize=False)
        if any(int(mode[k]) != 0 for k in NAMES):
            raise RuntimeError('A motor is not in position mode')
        raw = {k:int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
        error = {k: abs(raw[k]-poses[0]['raw_positions'][k])/COUNTS_PER_DEG for k in NAMES}
        if max(error.values()) > START_TOLERANCE_DEG:
            raise RuntimeError(f'Not at taught approach pose (largest joint difference {max(error.values()):.1f} deg)')
        last_id, _ = command_id()
        bus.sync_write('Goal_Position', raw, normalize=False)
        enabled = True
        bus.enable_torque(list(NAMES), num_retry=1)
        bus.sync_write('Goal_Position', raw, normalize=False)
        for pose in poses[1:]:
            goal = pose['raw_positions']
            start = {k:int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
            steps = max(1, int(np.ceil(max(abs(goal[k]-start[k]) for k in NAMES)/(STEP_DEG*COUNTS_PER_DEG))))
            print(f"Moving to {pose['name']} in {steps} steps; STOP is available on the UI.", flush=True)
            for i in range(1, steps+1):
                cid, command = command_id()
                if cid is not None and cid != last_id:
                    last_id = cid
                    if command == 'stop':
                        raise InterruptedError('STOP requested')
                target = {k:round(start[k]+(goal[k]-start[k])*i/steps) for k in NAMES}
                bus.sync_write('Goal_Position', target, normalize=False)
                time.sleep(.025)
                present = bus.sync_read('Present_Position', normalize=False)
                lag = max(abs(int(present[k])-target[k]) for k in NAMES)
                if lag > FOLLOW_LIMIT:
                    raise RuntimeError(f'Following error {lag} counts')
        print('Replay completed. Torque remains on; hold the robot before releasing.', flush=True)
    except BaseException:
        if enabled:
            try:
                current = bus.sync_read('Present_Position', normalize=False)
                bus.sync_write('Goal_Position', {k:int(current[k]) for k in NAMES}, normalize=False)
            except Exception:
                pass
        raise
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == '__main__':
    main()
