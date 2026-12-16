"""Compare two manually reported contacts at the same table mark, read-only.

The first contact is a recorded registration sample. The second is the current
joint stream. No result alone proves physical TCP accuracy.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
from rebuild.kinematics import ROOT, JOINTS, tool_pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sample', required=True, help='ID of the first recorded contact')
    args = parser.parse_args()
    folder = ROOT/'data/user_verification'
    original = json.loads((folder/'registration_samples'/f'{args.sample}.json').read_text())
    state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
    if abs(time.time()*1000-state['timestamp_ms']) > 2000:
        raise SystemExit('Joint data is stale')
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    contents = cal_path.read_bytes()
    if hashlib.sha256(contents).hexdigest() != original['motor_calibration_sha256']:
        raise SystemExit('Motor calibration changed since the first contact')
    cal = json.loads(contents)
    old, new = original['raw_positions'], state['raw_positions']
    delta = {n:(new[n]-old[n])*360/4095 for n in JOINTS}
    gripper_delta = (new['gripper']-old['gripper'])*360/4095
    T1, T2 = tool_pose(old,cal), tool_pose(new,cal)
    angle = np.degrees(np.arccos(np.clip((np.trace(T1[:3,:3].T @ T2[:3,:3])-1)/2, -1, 1)))
    tip = np.array([.001,0,.0063,1.])
    tcp_diff = (T2[:3,3]-T1[:3,3])*1000
    jaw_diff = ((T2@tip)[:3]-(T1@tip)[:3])*1000
    result = {'reference_sample':args.sample, 'reference_pixel':original['contact_pixel'],
              'second_timestamp_ms':state['timestamp_ms'], 'second_raw_positions':new,
              'joint_delta_deg':delta, 'gripper_delta_deg':gripper_delta,
              'tool_orientation_change_deg':float(angle),
              'nominal_tcp_displacement_mm':tcp_diff.tolist(),
              'nominal_tcp_distance_mm':float(np.linalg.norm(tcp_diff)),
              'nominal_fixed_jaw_displacement_mm':jaw_diff.tolist(),
              'nominal_fixed_jaw_distance_mm':float(np.linalg.norm(jaw_diff)),
              'same_physical_contact_independently_verified':False,
              'physical_tcp_verified':False, 'motion_sent':False,
              'note':'The user must touch the identical mark with the same point. A large residual does not by itself identify the cause.'}
    (folder/'tcp_repeat_check.json').write_text(json.dumps(result,indent=2))
    (folder/f'tcp_repeat_{args.sample}.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
