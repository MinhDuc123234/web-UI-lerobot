"""Open the gripper and make one slow, two-stage move to a high pen hover.

Uses the experimental head-camera/table/base registration. It does not descend
to the object or close the gripper. It stops on STOP, following error, or IK failure.
"""
import json
import math
import sys
import time
from pathlib import Path
import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from ik_preview import solve_preview
from so101_kinematics import JOINTS, degrees_from_raw, forward_kinematics
from robot_config import CAL_DIR, CAL_FILE, PORT, ROBOT_ID

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'rebuild'))
from workspace_registration import workspace_to_base_xy
DATA = ROOT/'ui/data'
NAMES = (*JOINTS, 'gripper')
OPEN_RAW = 1690
HOVER_Z_MM = 65.0
PIXEL = np.array([170.0, 248.0])  # approximate center of the white pen in the latest head view

def stop_command():
    try:
        value = json.loads((DATA/'command.json').read_text())
        return value.get('id'), value.get('cmd')
    except (OSError, ValueError):
        return None, None

def send_gripper_open(bus, start, last_id):
    span = OPEN_RAW-start
    if span < 0 or span > 450:
        raise RuntimeError(f'Unexpected gripper position {start}')
    steps = max(1, math.ceil(span/4))
    for i in range(1, steps+1):
        cid, cmd = stop_command()
        if cid is not None and cid != last_id and cmd == 'stop':
            raise InterruptedError('STOP requested')
        goal = dict((k, int(v)) for k, v in bus.sync_read('Present_Position', normalize=False).items())
        goal['gripper'] = round(start+span*i/steps)
        bus.sync_write('Goal_Position', goal, normalize=False)
        time.sleep(.03)
        actual = bus.sync_read('Present_Position', normalize=False)
        if abs(int(actual['gripper'])-goal['gripper']) > 80:
            raise RuntimeError('Gripper following error while opening')
    deadline = time.monotonic()+3
    while time.monotonic() < deadline:
        actual = bus.sync_read('Present_Position', normalize=False)
        if abs(int(actual['gripper'])-OPEN_RAW) <= 18:
            return {k:int(v) for k,v in actual.items()}
        time.sleep(.1)
    raise RuntimeError(f'Gripper did not settle open; actual {int(actual["gripper"])}')

def raw_from_ik(ik, seed, calibration):
    result = dict(seed)
    for joint in JOINTS:
        center = (calibration[joint]['range_min']+calibration[joint]['range_max'])/2
        result[joint] = int(round(ik['joint_degrees'][joint]*4095/360+center))
        if not calibration[joint]['range_min'] <= result[joint] <= calibration[joint]['range_max']:
            raise RuntimeError(f'{joint} IK result is outside calibrated limits')
    return result

def move_joint_segment(bus, start, goal, last_id):
    span = max(abs(goal[k]-start[k]) for k in NAMES)
    steps = max(1, math.ceil(span/(.20*4095/360)))
    for i in range(1, steps+1):
        cid, cmd = stop_command()
        if cid is not None and cid != last_id and cmd == 'stop':
            raise InterruptedError('STOP requested')
        command = {k:round(start[k]+(goal[k]-start[k])*i/steps) for k in NAMES}
        bus.sync_write('Goal_Position', command, normalize=False)
        time.sleep(.03)
        actual = bus.sync_read('Present_Position', normalize=False)
        lag = max(abs(int(actual[k])-command[k]) for k in NAMES)
        if lag > 110:
            raise RuntimeError(f'Following error {lag} counts')
    deadline = time.monotonic()+3
    while time.monotonic() < deadline:
        cid, cmd = stop_command()
        if cid is not None and cid != last_id and cmd == 'stop':
            raise InterruptedError('STOP requested while settling')
        actual = bus.sync_read('Present_Position', normalize=False)
        lag = max(abs(int(actual[k])-goal[k]) for k in NAMES)
        if lag <= 22:
            return {k:int(v) for k,v in actual.items()}, lag
        time.sleep(.1)
    raise RuntimeError(f'Arm did not settle at waypoint; following error {lag} counts')

def main():
    calibration = json.loads(CAL_FILE.read_text())
    workspace = json.loads((ROOT/'data/user_verification/workspace_calibration.json').read_text())
    registration = json.loads((ROOT/'data/user_verification/workspace_robot_registration_candidate.json').read_text())
    H = np.asarray(workspace['image_to_workspace_xy'], float)
    p = H @ np.r_[PIXEL, 1.0]
    workspace_xy = p[:2]/p[2]
    base_xy = workspace_to_base_xy(registration, workspace_xy)
    target = np.array([base_xy[0]*1000, base_xy[1]*1000, HOVER_Z_MM])
    robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID, calibration_dir=CAL_DIR,
                                               disable_torque_on_disconnect=False))
    bus = robot.bus
    bus.connect()
    last_id, _ = stop_command()
    try:
        if not bus.is_calibrated:
            raise RuntimeError('Motor calibration mismatch')
        modes = bus.sync_read('Operating_Mode', normalize=False)
        if any(int(modes[k]) != 0 for k in NAMES):
            raise RuntimeError('A motor is not in position mode')
        torque = bus.sync_read('Torque_Enable', normalize=False)
        if any(int(torque[k]) != 1 for k in NAMES):
            raise RuntimeError('All six servos must be torque-enabled')
        start = {k:int(v) for k,v in bus.sync_read('Present_Position', normalize=False).items()}
        bus.sync_write('Goal_Position', start, normalize=False)
        print(f'Opening gripper; object pixel {PIXEL.tolist()}, candidate hover {target.round(1).tolist()} mm.', flush=True)
        start = send_gripper_open(bus, start['gripper'], last_id)
        current_xyz = forward_kinematics(degrees_from_raw(start, calibration))[:3,3]*1000
        rise_target = np.array([current_xyz[0], current_xyz[1], HOVER_Z_MM])

        # Cartesian waypoints keep the tool high while moving over the table.
        points = []
        for endpoint, spacing in ((rise_target, 6.0), (target, 8.0)):
            origin = current_xyz.copy()
            count = max(1, math.ceil(np.linalg.norm(endpoint-origin)/spacing))
            for i in range(1, count+1):
                points.append(origin+(endpoint-origin)*(i/count))
            current_xyz = endpoint

        raw = start
        for index, point in enumerate(points, 1):
            ik = solve_preview(raw, calibration, point)
            if not ik['ok']:
                raise RuntimeError(f'IK failed at waypoint {index}/{len(points)}: {ik["position_error_mm"]:.1f} mm')
            goal = raw_from_ik(ik, raw, calibration)
            goal['gripper'] = OPEN_RAW
            raw, lag = move_joint_segment(bus, raw, goal, last_id)
            print(f'Waypoint {index}/{len(points)} reached; joint lag {lag} counts.', flush=True)
        final = bus.sync_read('Present_Position', normalize=False)
        fk = forward_kinematics(degrees_from_raw(final, calibration))[:3,3]*1000
        print(json.dumps({'result':'high hover reached; no descent or grasp command sent',
                          'target_mm':target.tolist(), 'actual_fk_mm':fk.tolist(),
                          'raw_positions':{k:int(v) for k,v in final.items()},
                          'candidate_registration_rms_mm':registration['fit_rms_mm'],
                          'collision_checked':False}, indent=2), flush=True)
    except BaseException:
        try:
            actual = bus.sync_read('Present_Position', normalize=False)
            bus.sync_write('Goal_Position', {k:int(actual[k]) for k in NAMES}, normalize=False)
        except Exception:
            pass
        raise
    finally:
        bus.disconnect(disable_torque=False)

if __name__ == '__main__':
    main()
