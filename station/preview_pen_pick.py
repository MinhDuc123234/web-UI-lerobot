"""Read-only IK preview for the current white pen using the experimental fit."""
import json
from pathlib import Path
import sys
import numpy as np
from ik_preview import solve_preview
from so101_kinematics import JOINTS, forward_kinematics, degrees_from_raw

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'rebuild'))
from workspace_registration import workspace_to_base_xy
pixel = np.array([170.0, 248.0])  # approximate center of the white pen in the live head image
workspace = json.loads((ROOT/'data/user_verification/workspace_calibration.json').read_text())
registration = json.loads((ROOT/'data/user_verification/workspace_robot_registration_candidate.json').read_text())
from robot_config import CAL_FILE as motor_path
motor = json.loads(motor_path.read_text())
H = np.asarray(workspace['image_to_workspace_xy'], float)
p = H @ np.r_[pixel, 1.0]
workspace_xy = p[:2]/p[2]
base_xy = workspace_to_base_xy(registration, workspace_xy)
state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
raw = state['raw_positions']

def preview_ik(start, target):
    # Permit at most 2 counts of telemetry jitter at captured limits for this read-only preview.
    # Physical motion code keeps its strict limit checks.
    seed = dict(start)
    for joint in JOINTS:
        low, high = motor[joint]['range_min'], motor[joint]['range_max']
        if low-seed[joint] > 2 or seed[joint]-high > 2:
            raise ValueError(f'{joint} is outside the saved calibration by more than 2 raw counts')
        seed[joint] = min(high, max(low, seed[joint]))
    return solve_preview(seed, motor, target)

# Reuse the previous candidate's approximate 50-mm-above-table hover height.
target_mm = [float(base_xy[0]*1000), float(base_xy[1]*1000), 65.0]
current = forward_kinematics(degrees_from_raw(raw, motor))[:3, 3]*1000
raise_target = [float(current[0]), float(current[1]), target_mm[2]]
raise_ik = preview_ik(raw, raise_target)
raised_raw = dict(raw)
for joint, angle in raise_ik['joint_degrees'].items():
    center = (motor[joint]['range_min']+motor[joint]['range_max'])/2
    raised_raw[joint] = round(angle*4095/360+center)
move_ik = preview_ik(raised_raw, target_mm)
print(json.dumps({'pixel_approx':pixel.tolist(), 'workspace_xy_m':workspace_xy.tolist(),
                  'base_xy_m_candidate':base_xy.tolist(), 'target_hover_mm':target_mm,
                  'current_fk_mm':current.tolist(), 'vertical_clearance':raise_ik,
                  'horizontal_approach':move_ik,
                  'registration_rms_mm':registration['fit_rms_mm'],
                  'registration_motion_ready':registration['motion_ready'],
                  'seed_jitter_tolerance_raw':2,
                  'collision_checked':False, 'motion_sent':False}, indent=2))
