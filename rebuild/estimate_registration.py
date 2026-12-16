"""Fit an unverified planar camera-workspace to robot-base registration."""
import hashlib
import json
from pathlib import Path

import numpy as np
from rebuild.kinematics import ROOT
from rebuild.workspace_registration import register_workspace


def main():
    folder = ROOT/'data/user_verification'
    workspace_bytes = (folder/'workspace_calibration.json').read_bytes()
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    cal_bytes = cal_path.read_bytes()
    workspace_id, cal_id = hashlib.sha256(workspace_bytes).hexdigest(), hashlib.sha256(cal_bytes).hexdigest()
    samples = []
    for path in sorted((folder/'registration_samples').glob('*.json')):
        item = json.loads(path.read_text())
        if item.get('workspace_sha256') == workspace_id and item.get('motor_calibration_sha256') == cal_id:
            samples.append(item)
    if len(samples) < 3:
        raise SystemExit(f'Need at least 3 current samples, found {len(samples)}')
    base = np.asarray([s['nominal_jaw_tip_base_m'] for s in samples], float)
    workspace = np.asarray([s['workspace_xy_m'] for s in samples], float)
    result = register_workspace(base[:,:2], workspace)
    pairs = []
    for i in range(len(samples)):
        for j in range(i+1, len(samples)):
            workspace_mm = float(np.linalg.norm(workspace[i]-workspace[j])*1000)
            base_mm = float(np.linalg.norm(base[i,:2]-base[j,:2])*1000)
            pairs.append({'samples':[i+1,j+1], 'workspace_distance_mm':workspace_mm,
                          'fk_distance_mm':base_mm, 'difference_mm':abs(workspace_mm-base_mm)})
    result.update(sample_count=len(samples), workspace_sha256=workspace_id, calibration_sha256=cal_id,
                  nominal_contact_height_m=float(np.median(base[:,2])),
                  nominal_height_spread_mm=float(np.ptp(base[:,2])*1000),
                  pairwise_distances=pairs,
                  fingertip_pad_offset_verified=False,
                  note='Fit uses nominal unpadded fixed-jaw tip; pixel contacts are approximate and physical verification is required.')
    (folder/'workspace_robot_registration.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
