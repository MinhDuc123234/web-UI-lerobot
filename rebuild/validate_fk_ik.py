"""Check FK->position IK round trips around the live robot pose; no hardware writes."""
import hashlib
import json
import time
from pathlib import Path

import numpy as np
from rebuild.kinematics import ROOT, JOINTS, tool_pose, position_ik


def main():
    state = json.loads((ROOT/'ui/data/joint-monitor.json').read_text())
    if abs(time.time()*1000-state['timestamp_ms']) > 3000:
        raise SystemExit('Joint stream is stale')
    path = Path.home()/'.cache/huggingface/lerobot/calibration/robots/so_follower/follower_com7.json'
    contents = path.read_bytes()
    calibration = json.loads(contents)
    seed = state['raw_positions']
    rng = np.random.default_rng(101)
    errors, failures = [], []
    for i in range(25):
        target_raw = dict(seed)
        for name in JOINTS:
            low, high = calibration[name]['range_min'], calibration[name]['range_max']
            target_raw[name] = int(np.clip(seed[name]+rng.integers(-60, 61), low, high))
        target = tool_pose(target_raw, calibration)[:3, 3]
        result = position_ik(seed, calibration, target)
        errors.append(result['position_error_mm'])
        if not result['ok']:
            failures.append(i)
    output = {'calibration_sha256':hashlib.sha256(contents).hexdigest(),
              'samples':len(errors), 'max_error_mm':max(errors),
              'median_error_mm':float(np.median(errors)), 'failed_samples':failures,
              'orientation_constrained':False, 'collision_checked':False,
              'physical_accuracy_verified':False, 'motion_sent':False,
              'scope':'Synthetic nearby reachable FK targets from current encoders; not an independent physical accuracy test.'}
    folder = ROOT/'data/user_verification'
    folder.mkdir(parents=True, exist_ok=True)
    (folder/'fk_ik_report.json').write_text(json.dumps(output, indent=2))
    print(json.dumps(output, indent=2))


if __name__ == '__main__':
    main()
