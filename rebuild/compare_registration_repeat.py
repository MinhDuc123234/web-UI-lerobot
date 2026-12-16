"""Compare the original three-point fit with a repeat contact at point 2.

Creates a candidate report only. It does not replace the original data or
mark the registration as physically verified.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from rebuild.kinematics import ROOT, tool_pose
from rebuild.workspace_registration import register_workspace


def main():
    folder = ROOT/'data/user_verification'
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    cal_bytes = cal_path.read_bytes()
    cal = json.loads(cal_bytes)
    ws_id = hashlib.sha256((folder/'workspace_calibration.json').read_bytes()).hexdigest()
    cal_id = hashlib.sha256(cal_bytes).hexdigest()
    samples = [json.loads(p.read_text()) for p in sorted((folder/'registration_samples').glob('*.json'))]
    samples = [s for s in samples if s['workspace_sha256']==ws_id and s['motor_calibration_sha256']==cal_id]
    if len(samples) != 3:
        raise SystemExit('Expected three original samples from the current workspace and motor calibration')
    repeat = json.loads((folder/'tcp_repeat_check.json').read_text())
    if repeat['reference_sample'] != '1796804277416386500' or abs(repeat['gripper_delta_deg']) > 2:
        raise SystemExit('The latest repeat is not the point-2 contact or the jaw opening changed')
    workspace = np.asarray([s['workspace_xy_m'] for s in samples],float)
    original_base = np.asarray([s['nominal_jaw_tip_base_m'] for s in samples],float)
    candidate_base = original_base.copy()
    candidate_base[1] = (tool_pose(repeat['second_raw_positions'],cal) @ np.array([.001,0,.0063,1.]))[:3]
    original = register_workspace(original_base[:,:2],workspace)
    candidate = register_workspace(candidate_base[:,:2],workspace)
    candidate.update({'sample_count':3, 'point_2_source':'repeat contact',
                      'original_point_2_retained':True,
                      'original_fit_rms_mm':original['fit_rms_mm'],
                      'original_pair_2_3_xy_cm':float(np.linalg.norm(original_base[1,:2]-original_base[2,:2])*100),
                      'candidate_pair_2_3_xy_cm':float(np.linalg.norm(candidate_base[1,:2]-candidate_base[2,:2])*100),
                      'user_reported_pair_2_3_cm':14.,
                      'nominal_height_spread_mm':float(np.ptp(candidate_base[:,2])*1000),
                      'workspace_sha256':ws_id, 'calibration_sha256':cal_id,
                      'physical_contact_verified':False, 'motion_ready':False,
                      'note':'A better numerical fit does not prove correct contact or justify choosing this sample without validation.'})
    (folder/'workspace_robot_registration_candidate.json').write_text(json.dumps(candidate,indent=2))
    print(json.dumps(candidate,indent=2))


if __name__ == '__main__':
    main()
