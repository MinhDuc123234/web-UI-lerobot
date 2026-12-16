"""Bounded diagnostic: can a small TCP contact offset explain the three samples?

This is underdetermined by a small sample count. It does not calibrate or alter
the TCP, establish physical accuracy, or authorize motion.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from rebuild.kinematics import ROOT, tool_pose
from rebuild.workspace_registration import register_workspace


def main():
    folder = ROOT/'data/user_verification'
    cal_path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    cal_bytes = cal_path.read_bytes()
    calibration = json.loads(cal_bytes)
    ws_bytes = (folder/'workspace_calibration.json').read_bytes()
    cal_id, ws_id = hashlib.sha256(cal_bytes).hexdigest(), hashlib.sha256(ws_bytes).hexdigest()
    samples = [json.loads(p.read_text()) for p in sorted((folder/'registration_samples').glob('*.json'))]
    samples = [s for s in samples if s['motor_calibration_sha256']==cal_id and s['workspace_sha256']==ws_id]
    if len(samples) < 3:
        raise SystemExit('At least three matching samples are required')
    poses = np.array([tool_pose(s['raw_positions'],calibration) for s in samples])
    workspace = np.array([s['workspace_xy_m'] for s in samples])
    nominal = np.array([.001,0,.0063])
    points = np.array([T[:3,3]+T[:3,:3]@nominal for T in poses])
    initial = register_workspace(points[:,:2],workspace)
    R0 = np.asarray(initial['R_workspace_base_xy'])
    reflected = bool(initial['workspace_axes_reflected_relative_to_base_xy'])
    flip = np.diag([1.,-1. if reflected else 1.])
    theta = np.arctan2(R0[1,0],R0[0,0])
    p0 = np.r_[theta, initial['t_workspace_base_xy_m'], np.zeros(3), np.median(points[:,2])]

    def residual(p):
        c,s = np.cos(p[0]),np.sin(p[0])
        R = np.array([[c,-s],[s,c]]) @ flip
        xyz = np.array([T[:3,3]+T[:3,:3]@(nominal+p[3:6]) for T in poses])
        xy = (R@xyz[:,:2].T).T+p[1:3]
        return np.r_[(xy-workspace).ravel(), xyz[:,2]-p[6]]*1000

    lower = [-np.inf,-np.inf,-np.inf,-.01,-.01,-.01,-np.inf]
    upper = [np.inf,np.inf,np.inf,.01,.01,.01,np.inf]
    result = least_squares(residual,p0,bounds=(lower,upper),max_nfev=1000)
    def stats(p):
        r=residual(p)
        return {'xy_rms_mm':float(np.sqrt(np.mean(np.sum(r[:2*len(samples)].reshape(-1,2)**2,axis=1)))),
                'height_rms_mm':float(np.sqrt(np.mean(r[2*len(samples):]**2)))}
    report = {'samples':len(samples), 'nominal':stats(p0), 'hypothetical_bounded_offset':stats(result.x),
              'offset_bound_per_axis_mm':10, 'fitted_offset_mm':(result.x[3:6]*1000).tolist(),
              'physically_verified':False, 'applied_to_robot':False,
              'note':'Exploratory fit with only three samples; the 10 mm bound is hypothetical and parameters are not uniquely established.'}
    (folder/'registration_diagnostic.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
