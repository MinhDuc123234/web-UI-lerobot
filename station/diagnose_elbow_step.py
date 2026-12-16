"""Check elbow ID 3 with one small, upward-predicted step and return to start."""
import json
import time
from pathlib import Path
import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics
from robot_config import CAL_DIR, CAL_FILE, PORT, ROBOT_ID

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'ui/data'
JOINT = 'elbow_flex'
STEP = 10

def wait_position(bus, target, other_start, last_id, timeout=2.0):
    end = time.monotonic()+timeout
    last = None
    while time.monotonic() < end:
        command = json.loads((DATA/'command.json').read_text())
        cid, cmd = command.get('id'), command.get('cmd')
        if cid is not None and cid != last_id and cmd == 'stop':
            raise InterruptedError('STOP requested')
        state = {k:int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
        last = state
        error = abs(state[JOINT]-target)
        if error <= 4:
            if any(abs(state[k]-other_start[k]) > 10 for k in JOINTS if k != JOINT):
                raise RuntimeError('A non-elbow joint drifted during the diagnostic')
            return state
        if error > 30:
            raise RuntimeError(f'Elbow following error {error} counts')
        time.sleep(.05)
    raise RuntimeError(f'Elbow did not settle; actual={last[JOINT]}, target={target}')

def main():
    calibration = json.loads(CAL_FILE.read_text())
    robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID, calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    moved = False
    try:
        if not bus.is_calibrated:
            raise RuntimeError('Motor calibration mismatch')
        torque = bus.sync_read('Torque_Enable', normalize=False)
        modes = bus.sync_read('Operating_Mode', normalize=False)
        if int(torque[JOINT]) != 1 or int(modes[JOINT]) != 0:
            raise RuntimeError('Elbow torque is not enabled in position mode')
        start = {k:int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
        limits = calibration[JOINT]
        baseline_z = forward_kinematics(degrees_from_raw(start, calibration))[2,3]
        options = []
        for delta in (-STEP, STEP):
            candidate = dict(start)
            candidate[JOINT] += delta
            if limits['range_min'] <= candidate[JOINT] <= limits['range_max']:
                z = forward_kinematics(degrees_from_raw(candidate, calibration))[2,3]
                options.append((z-baseline_z, candidate[JOINT]))
        if not options:
            raise RuntimeError('No calibrated elbow step available')
        rise_m, target = max(options)
        if rise_m <= 0:
            raise RuntimeError('Neither small elbow direction predicts an upward tool motion')
        print(json.dumps({'elbow_id':3, 'start_raw':start[JOINT], 'test_target_raw':target,
                          'predicted_tool_rise_mm':rise_m*1000}, indent=2), flush=True)
        command = json.loads((DATA/'command.json').read_text())
        last_id = command.get('id')
        bus.write('Goal_Position', JOINT, start[JOINT], normalize=False, num_retry=1)
        bus.write('Goal_Position', JOINT, target, normalize=False, num_retry=1)
        moved = True
        actual = wait_position(bus, target, start, last_id)
        print(f'Elbow reached test step: {actual[JOINT]} (requested {target}).', flush=True)
        bus.write('Goal_Position', JOINT, start[JOINT], normalize=False, num_retry=1)
        returned = wait_position(bus, start[JOINT], start, last_id)
        print(f'Elbow returned to {returned[JOINT]}; other arm joints remained within 10 counts.', flush=True)
    except BaseException:
        if moved:
            try:
                actual = bus.sync_read('Present_Position', normalize=False)
                bus.write('Goal_Position', JOINT, int(actual[JOINT]), normalize=False)
            except Exception:
                pass
        raise
    finally:
        bus.disconnect(disable_torque=False)

if __name__ == '__main__':
    main()
