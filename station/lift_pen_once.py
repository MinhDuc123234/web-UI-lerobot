"""Prepare or run one small, position-only lift from the current pose.

The first step is --prepare (read-only). --run consumes that recent plan and
refuses if calibration or measured joints changed. STOP is the UI button.
It does not recognize an object or verify grasp force or full arm clearance.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from ik_preview import solve_preview
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics
from robot_config import CAL_DIR, CAL_FILE, PORT, ROBOT_ID

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'ui/data'
PLAN = ROOT/'data/taught_poses/current_lift_plan.json'
NAMES = (*JOINTS, 'gripper')


def stop_command():
    try:
        command = json.loads((DATA/'command.json').read_text())
        return command.get('id'), command.get('cmd')
    except (OSError, ValueError):
        return None, None


def prepare(cal_bytes):
    state = json.loads((DATA/'joint-monitor.json').read_text())
    # Allow a one-shot hardware read to release COM7 before this preview starts.
    # The run phase rereads live positions and refuses if they differ from this state.
    if abs(time.time()*1000-state['timestamp_ms']) > 10000:
        raise RuntimeError('Joint stream is stale')
    cal = json.loads(cal_bytes)
    start = {k:int(state['raw_positions'][k]) for k in NAMES}
    initial = forward_kinematics(degrees_from_raw(start, cal))
    target = initial[:3,3]*1000 + np.array([0.,0.,20.])
    solution = solve_preview(start, cal, target)
    if not solution['ok'] or max(abs(v) for v in solution['joint_delta_deg'].values()) > 20:
        raise RuntimeError('No small valid IK solution')
    goal = dict(start)
    goal.update({k: start[k]+round(solution['joint_delta_deg'][k]*4095/360) for k in JOINTS})
    # Bound the Z displacement of an unknown rigid tip within 60 mm of the
    # URDF tool origin. This is not a full-robot collision or calibration check.
    worst = 0.
    for s in np.linspace(0,1,101):
        raw = {k: start[k]+(goal[k]-start[k])*s for k in NAMES}
        T = forward_kinematics(degrees_from_raw(raw, cal))
        bound_mm = (T[2,3]-initial[2,3])*1000 - 60*np.linalg.norm(T[2,:3]-initial[2,:3])
        worst = min(worst, float(bound_mm))
    if worst < -1.:
        raise RuntimeError(f'Cannot rule out downward tool motion (bound {worst:.1f} mm)')
    report = {'timestamp_ms': time.time()*1000, 'calibration_sha256': hashlib.sha256(cal_bytes).hexdigest(),
              'start':start, 'goal':goal, 'ik_error_mm':solution['position_error_mm'],
              'joint_delta_deg':solution['joint_delta_deg'], 'tip_down_bound_mm':worst,
              'motion_executed':False, 'collision_checked':False}
    PLAN.parent.mkdir(parents=True, exist_ok=True)
    PLAN.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


def run(cal_bytes):
    plan = json.loads(PLAN.read_text())
    if abs(time.time()*1000-plan['timestamp_ms']) > 45000:
        raise RuntimeError('Lift plan expired; prepare a new one')
    if hashlib.sha256(cal_bytes).hexdigest() != plan['calibration_sha256']:
        raise RuntimeError('Calibration changed since preparation')
    cal = json.loads(cal_bytes)
    start, goal = plan['start'], plan['goal']
    if any(not cal[k]['range_min'] <= goal[k] <= cal[k]['range_max'] for k in NAMES):
        raise RuntimeError('Target outside calibrated limits')
    robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID, calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    enabled = False
    try:
        if not bus.is_calibrated:
            raise RuntimeError('File and motor calibration mismatch')
        modes = bus.sync_read('Operating_Mode', normalize=False)
        if any(int(modes[k]) != 0 for k in NAMES):
            raise RuntimeError('A motor is not in position mode')
        current = {k:int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
        if max(abs(current[k]-start[k]) for k in NAMES) > 12:
            raise RuntimeError('Robot moved since plan was prepared')
        last_id, _ = stop_command()
        bus.sync_write('Goal_Position', current, normalize=False)
        enabled = True
        bus.enable_torque(list(NAMES), num_retry=1)
        bus.sync_write('Goal_Position', current, normalize=False)
        span = max(abs(goal[k]-current[k]) for k in NAMES)
        steps = max(1, int(np.ceil(span/(.15*4095/360))))
        print(f'Lifting slowly in {steps} steps. UI STOP is active.', flush=True)
        for i in range(1, steps+1):
            cid, cmd = stop_command()
            if cid is not None and cid != last_id:
                last_id = cid
                if cmd == 'stop':
                    raise InterruptedError('STOP requested')
            step = {k:round(current[k]+(goal[k]-current[k])*i/steps) for k in NAMES}
            bus.sync_write('Goal_Position', step, normalize=False)
            time.sleep(.025)
            actual = bus.sync_read('Present_Position', normalize=False)
            lag = max(abs(int(actual[k])-step[k]) for k in NAMES)
            if lag > 110:
                raise RuntimeError(f'Following error {lag} counts')
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            cid, cmd = stop_command()
            if cid is not None and cid != last_id and cmd == 'stop':
                raise InterruptedError('STOP requested while settling')
            actual = bus.sync_read('Present_Position', normalize=False)
            lag = max(abs(int(actual[k])-goal[k]) for k in JOINTS)
            if lag <= 18:
                break
            time.sleep(.1)
        else:
            raise RuntimeError(f'Arm did not settle at lift target; following error {lag} counts')
        print(f'Lift target reached; final max joint error {lag} counts.', flush=True)
        print('Lift motion completed; torque stays enabled.', flush=True)
    except BaseException:
        if enabled:
            try:
                actual = bus.sync_read('Present_Position', normalize=False)
                bus.sync_write('Goal_Position', {k:int(actual[k]) for k in NAMES}, normalize=False)
            except Exception:
                pass
        raise
    finally:
        bus.disconnect(disable_torque=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--prepare', action='store_true')
    group.add_argument('--run', action='store_true')
    args = parser.parse_args()
    contents = CAL_FILE.read_bytes()
    prepare(contents) if args.prepare else run(contents)


if __name__ == '__main__':
    main()
