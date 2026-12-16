"""Open only the SO-101 gripper to the manually taught open position.

Dry-run by default. --run requires a fresh plan, checks the gripper's motor
mode/limits and follows UI STOP. It does not move or enable the arm joints.
"""
import argparse
import json
import sys
import time
from pathlib import Path
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'station'))
from robot_config import CAL_DIR, CAL_FILE, PORT, ROBOT_ID
DATA = ROOT/'ui/data'


def get_stop():
    try:
        command = json.loads((DATA/'command.json').read_text())
        return command.get('id'), command.get('cmd')
    except (OSError, ValueError):
        return None, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true')
    args = parser.parse_args()
    c = json.loads(CAL_FILE.read_text())
    pose = json.loads((ROOT/'data/taught_poses/approach.json').read_text())
    state = json.loads((DATA/'joint-monitor.json').read_text())
    # Live motor position is checked again after opening the bus in run mode.
    if abs(time.time()*1000-state['timestamp_ms']) > (30000 if args.run else 5000):
        raise SystemExit('Live joint state is stale')
    initial, goal = int(state['raw_positions']['gripper']), int(pose['raw_positions']['gripper'])
    limits = c['gripper']
    if not limits['range_min'] <= initial <= goal <= limits['range_max']:
        raise SystemExit('Taught target is not an opening within calibrated gripper limits')
    if goal-initial > 512:
        raise SystemExit('Requested opening exceeds the bounded step limit')
    print(f'Gripper open from {initial} to {goal}; arm joints are not commanded.', flush=True)
    if not args.run:
        return
    robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID, calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    enabled = False
    try:
        if not bus.is_calibrated:
            raise RuntimeError('Motor calibration mismatch')
        mode = int(bus.read('Operating_Mode','gripper',normalize=False))
        actual = int(bus.read('Present_Position','gripper',normalize=False))
        if mode != 0 or abs(actual-initial) > 12:
            raise RuntimeError('Gripper changed or is not in position mode')
        last_id, last_cmd = get_stop()
        if last_cmd == 'stop' and last_id:
            try:
                if time.time()*1000 - int(last_id.split('-')[0]) < 3000:
                    raise InterruptedError('Recent STOP request')
            except ValueError:
                pass
        bus.write('Goal_Position','gripper',actual,normalize=False,num_retry=1)
        enabled = True
        bus.enable_torque(['gripper'],num_retry=1)
        span = goal-actual
        steps = max(1,(span+1)//2)
        for i in range(1,steps+1):
            cid, cmd = get_stop()
            if cid is not None and cid != last_id:
                last_id = cid
                if cmd == 'stop':
                    raise InterruptedError('STOP requested')
            target = round(actual + span*i/steps)
            bus.write('Goal_Position','gripper',target,normalize=False,num_retry=1)
            time.sleep(.025)
            measured = int(bus.read('Present_Position','gripper',normalize=False,num_retry=1))
            if abs(measured-target) > 70:
                raise RuntimeError(f'Gripper following error {abs(measured-target)} counts')
        print('Gripper opening completed. Gripper torque remains on.',flush=True)
    except BaseException:
        if enabled:
            try:
                measured = int(bus.read('Present_Position','gripper',normalize=False))
                bus.write('Goal_Position','gripper',measured,normalize=False)
            except Exception:
                pass
        raise
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == '__main__':
    main()
