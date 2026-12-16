"""Slowly close only the SO-101 gripper to the taught test position."""
import json
import time
from pathlib import Path
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from robot_config import CAL_DIR, CAL_FILE, PORT, ROBOT_ID

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'ui/data'
GOAL = 1384

def stop_command():
    try:
        value = json.loads((DATA/'command.json').read_text())
        return value.get('id'), value.get('cmd')
    except (OSError, ValueError):
        return None, None

def main():
    cal = json.loads(CAL_FILE.read_text())['gripper']
    state = json.loads((DATA/'joint-monitor.json').read_text())
    if abs(time.time()*1000-state['timestamp_ms']) > 30000:
        raise RuntimeError('Joint monitor is stale')
    start = int(state['raw_positions']['gripper'])
    if not cal['range_min'] <= GOAL < start <= cal['range_max'] or start-GOAL > 400:
        raise RuntimeError('Gripper close target is outside the bounded calibrated range')
    robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID, calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    enabled = False
    try:
        if not bus.is_calibrated:
            raise RuntimeError('Motor calibration mismatch')
        mode = int(bus.read('Operating_Mode', 'gripper', normalize=False))
        actual = int(bus.read('Present_Position', 'gripper', normalize=False))
        if mode != 0 or abs(actual-start) > 15:
            raise RuntimeError('Gripper moved or is not in position mode')
        last_id, _ = stop_command()
        bus.write('Goal_Position', 'gripper', actual, normalize=False, num_retry=1)
        bus.enable_torque(['gripper'], num_retry=1)
        enabled = True
        span = GOAL-actual
        steps = max(1, (abs(span)+3)//4)
        for i in range(1, steps+1):
            cid, cmd = stop_command()
            if cid is not None and cid != last_id and cmd == 'stop':
                raise InterruptedError('STOP requested')
            target = round(actual + span*i/steps)
            bus.write('Goal_Position', 'gripper', target, normalize=False, num_retry=1)
            time.sleep(.03)
            measured = int(bus.read('Present_Position', 'gripper', normalize=False, num_retry=1))
            if abs(measured-target) > 80:
                raise RuntimeError(f'Gripper following error {abs(measured-target)} counts')
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            measured = int(bus.read('Present_Position', 'gripper', normalize=False, num_retry=1))
            if abs(measured-GOAL) <= 12:
                print(f'Gripper reached {measured}; arm joints were not commanded; torque remains on.', flush=True)
                return
            time.sleep(.1)
        raise RuntimeError(f'Gripper did not settle at {GOAL}; last position {measured}')
    except BaseException:
        if enabled:
            try:
                measured = int(bus.read('Present_Position', 'gripper', normalize=False))
                bus.write('Goal_Position', 'gripper', measured, normalize=False)
            except Exception:
                pass
        raise
    finally:
        bus.disconnect(disable_torque=False)

if __name__ == '__main__':
    main()
