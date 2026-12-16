"""Check recorded poses and report joint-space motions; never commands motors."""
import hashlib
import json
import time
from pathlib import Path
import numpy as np
from so101_kinematics import degrees_from_raw, forward_kinematics

ROOT = Path(__file__).resolve().parents[1]
CAL = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
NAMES = ('approach', 'grasp', 'lift')


def main():
    calibration_bytes = CAL.read_bytes()
    calibration = json.loads(calibration_bytes)
    current_id = hashlib.sha256(calibration_bytes).hexdigest()
    state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
    if abs(time.time()*1000 - state['timestamp_ms']) > 3000:
        raise SystemExit('Joint stream is stale')
    poses = [json.loads((ROOT/'data/taught_poses'/f'{name}.json').read_text()) for name in NAMES]
    old_ids = {p['calibration_sha256'] for p in poses}
    provenance = 'current' if old_ids == {current_id} else 'changed'
    if provenance == 'changed':
        backups = list((ROOT/'data/calibration_backups').glob('*.json'))
        matches = [b for b in backups if hashlib.sha256(b.read_bytes()).hexdigest() in old_ids]
        if len(old_ids) != 1 or not matches:
            raise SystemExit('Recorded calibration does not match current calibration or a backup')
        old = json.loads(matches[0].read_text())
        modified = json.loads(json.dumps(old))
        modified['elbow_flex']['range_max'] = calibration['elbow_flex']['range_max']
        if modified != calibration or calibration['elbow_flex']['range_max'] < old['elbow_flex']['range_max']:
            raise SystemExit('Calibration changed beyond the recorded elbow maximum')
        provenance = 'only elbow maximum expanded; raw positions unchanged'
    for pose in poses:
        raw = pose['raw_positions']
        if set(raw) != set(calibration) or any(not calibration[k]['range_min'] <= raw[k] <= calibration[k]['range_max'] for k in calibration):
            raise SystemExit(f"Pose {pose['name']} has an out-of-range motor")
    current = state['raw_positions']
    segments = []
    for pose in poses:
        delta = {k: round((pose['raw_positions'][k]-current[k])*360/4095, 1) for k in current}
        end = pose['raw_positions']
        heights = []
        for fraction in np.linspace(0, 1, 101):
            raw = {k: (1-fraction)*current[k] + fraction*end[k] for k in current}
            heights.append(float(forward_kinematics(degrees_from_raw(raw, calibration))[2, 3]*1000))
        segments.append({'to':pose['name'], 'joint_delta_deg':delta,
                         'max_joint_delta_deg':max(abs(v) for v in delta.values()),
                         'model_tool_start_z_mm':round(heights[0], 1),
                         'model_tool_end_z_mm':round(heights[-1], 1),
                         'model_tool_min_z_mm':round(min(heights), 1)})
        current = pose['raw_positions']
    report = {'poses':list(NAMES), 'calibration':provenance, 'segments':segments,
              'collision_checked':False, 'object_position_verified':False,
              'motion_executed':False,
              'note':'Height is the URDF tool origin, not attached fingertips. Joint limits do not validate collision clearance or grasp force.'}
    (ROOT/'data/taught_poses/plan_preview.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
